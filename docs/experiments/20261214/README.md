# UR3 — kết quả thực nghiệm hai Kinect ngày 14/12/2026

Các phép thử phát lại dùng hiệu chuẩn đã lưu ở mốc `7224774`. Mục tiêu là đánh giá tọa độ cổ tay trái ID 16 khi hai camera cùng quan sát, khi một góc bị che và khi đầu ra chuyển nguồn.

## Kết quả chính

| Lượt | Kết quả |
|---|---|
| Bag 16, hai góc nhìn rõ | Cả 124/124 cặp có ID 16 ở hai phía. Khoảng cách 3D giữa hai camera có trung vị 31,0 mm và P90 53,4 mm. |
| Bag 17, một chu kỳ che khuất | BACK cung cấp tọa độ ở cả 41 cặp FRONT thiếu. Kiểm tra 3D giữ 222/223 cặp và giảm bước lớn nhất từ 283,2 xuống 74,1 mm trên cùng 219 bước. |
| Bag 20, lượt có `landmarks_json` | 155/155 cặp có hai tọa độ 3D ghép được cả hai điểm tin cậy 2D. Sau lọc vùng, kiểm tra 3D giảm P90 từ 250,0 xuống 94,6 mm trên cùng 93 bước. Độ phủ giảm từ 144/225 xuống 111/225 cặp. |

Overlay ghi nhận hai dạng lỗi cần phân biệt: bám người phía sau khi người thử đang ngoài vùng thao tác, và lấy độ sâu ở bề mặt lân cận khi khung xương vẫn bám người thử. Các kết quả đo độ liên tục và độ phủ. Đánh giá độ chính xác vị trí cổ tay cần dữ liệu tham chiếu.

## Hình đối chiếu

| Bước | Ảnh |
|---|---|
| 11, FRONT bắt lại | [Overlay](figures/11_overlay_front_bat_lai.webp) |
| 13, ba lần FRONT bắt lại | [Lần 1](figures/13_overlay_front_bat_lai_01.webp), [lần 2](figures/13_overlay_front_bat_lai_02.webp), [lần 3](figures/13_overlay_front_bat_lai_03.webp) |
| 15, kiểm tra bám người và cặp lệch lớn | [Bám mục tiêu](figures/15_overlay_mot_nguoi.webp), [cặp lệch lớn](figures/15_overlay_cap_lech_lon.webp) |
| 16, đối chứng depth FRONT | [Overlay](figures/16_overlay_depth_front.webp) |
| 17, che khuất và bắt lại | [Overlay](figures/17_overlay_che_va_bat_lai.webp) |
| 19, cặp vượt ngưỡng | [Overlay](figures/19_overlay_cap_vuot_nguong_bag17.webp) |
| 21, chẩn đoán lệch trên bag 20 | [Overlay](figures/21_overlay_cap_lech_bag20.webp) |
| 23, chẩn đoán sau lọc vùng | [Overlay](figures/23_overlay_sau_loc_bag20.webp) |

## Chạy trên máy lab

```bash
cd ~/ur3_hri_dev_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 docs/experiments/20261214/UR3_so_sanh_lam_muot.py
```

Nếu tải riêng script, thay đường dẫn Python bằng đường dẫn đến tệp đã tải. Script mặc định tìm hai bag trong `~/ur3_experiment_data/bao_cao_20261212`. Dùng `--folder` nếu lưu ở thư mục khác. Các bag ngày 14/12 và tệp kết quả chi tiết nằm trong `~/ur3_experiment_data/bao_cao_20261214` trên máy lab. Giữ các script ngày 14/12 trong cùng thư mục để Python tìm được các mô-đun liên quan.

## Phép đo

- Cổ tay trái theo ánh xạ đã kiểm tra trong phiên trước là ID 16. Camera sau được đưa về hệ Kinect trước để dùng cùng phép hiệu chuẩn sang `base_link`.
- Ghép mẫu một đối một trong 100 ms và dùng dấu thời gian FRONT làm mốc của cặp. Sau khoảng thiếu mẫu hoặc khoảng thời gian trên 300 ms, khởi tạo lại bộ lọc từ mẫu hợp lệ mới.
- Bag 04 so bước dịch chuyển đầu tiên sau giả lập chuyển nguồn với bước giữ nguồn, dùng cùng trạng thái ban đầu và cùng cặp thời điểm. Bag 05 chạy liên tục theo quy tắc FRONT ưu tiên và BACK bù.
- EMA sử dụng hệ số cập nhật `1 - exp(-dt/tau)`. Mốc `tau=0` là chuyển trực tiếp. So thêm ba mức 80, 150 và 250 ms.
- Độ trễ ước lượng bằng cách dịch tín hiệu trực tiếp trong phạm vi 0–400 ms rồi so với đầu ra lọc ở các đoạn một nguồn đang chuyển động. Chỉ báo khi có ít nhất 12 mẫu đạt điều kiện. Đây là độ trễ tương đối với tín hiệu trực tiếp.

Kết quả lưu vào `08_so_sanh_lam_muot.txt`, `08_bag04_chuyen_gia_lap.csv` và `08_bag05_phat_lai.csv` trong thư mục bag.

## Kết quả bước 08 trên bag thật

Bag 04 có 69 cặp ghép, 67 thời điểm đổi nguồn giả lập mỗi chiều. Bag 05 có 188 cặp, cả bốn phương án giữ được 188/188.

| Phương án | Bag 04 FRONT → BACK / BACK → FRONT, trung vị | Bag 05 FRONT → BACK / BACK → FRONT, một sự kiện mỗi chiều | Trễ tương đối |
|---|---:|---:|---:|
| Trực tiếp | 57,3 / 57,9 mm | 491,5 / 48,2 mm | 0 ms |
| EMA 80 ms | 48,2 / 48,8 mm | 433,3 / 52,1 mm | 20 ms |
| EMA 150 ms | 35,4 / 36,5 mm | 335,0 / 60,1 mm | 70 ms |
| EMA 250 ms | 25,2 / 26,1 mm | 243,6 / 66,4 mm | 110 ms |

## Bước 09 — lọc trong lúc đổi nguồn

Chạy `UR3_lam_muot_khi_doi_nguon.py` từ gốc repo, với file bước 08 nằm cùng thư mục. Giữ nguyên quy tắc chọn FRONT ưu tiên và BACK bù. FADE300 lấy độ lệch giữa điểm đầu ra trước khi đổi và điểm trực tiếp sau khi đổi, rồi giảm tuyến tính phần hiệu chỉnh về 0 trong 300 ms tính từ mẫu trước chuyển. Nếu mất cả hai nguồn hoặc cách mẫu trước quá 300 ms, dùng điểm hợp lệ mới để bắt đầu lại.

Bag 04 giả lập từng chiều trên các mốc đủ dữ liệu, ba phương án bắt đầu từ cùng điểm ngay trước khi chuyển. Bag 05 chạy lại toàn bộ. So bước đầu và bước lớn nhất trong cửa sổ 600 ms để phát hiện bước dịch chuyển bị dời sang mẫu sau. Các cửa sổ ngắn hơn được đánh dấu, thống kê đỉnh của bag 04 chỉ dùng cửa sổ đủ. Độ trễ trong đoạn giữ nguồn đo bằng cùng quy ước bước 08.

Ba tệp đầu ra là `09_so_sanh_lam_muot_khi_doi_nguon.txt`, `09_bag04_chuyen_gia_lap.csv` và `09_bag05_su_kien_chuyen_nguon.csv`.

## Kết quả bước 09–10 trên bag thật

Trong 59 cửa sổ đủ 600 ms mỗi chiều của bag 04, FADE300 giảm đỉnh dịch chuyển trung vị từ 57,2 xuống 30,1 mm (FRONT → BACK) và từ 57,4 xuống 32,0 mm (BACK → FRONT). Trên bag 05, FADE300 giảm đỉnh FRONT → BACK từ 491,5 xuống 280,3 mm. Khi BACK → FRONT, FADE300 giảm bước đầu từ 48,2 xuống 24,4 mm nhưng đỉnh tăng từ 97,3 lên 116,0 mm. Sau lần chuyển 159,7 ms, FRONT tự nó dịch 97,3 mm và biến thiên phần hiệu chỉnh có độ lớn 23,9 mm. Cả hai góp vào bước 116,0 mm theo phép cộng vectơ.

## Bước 11 — đối chiếu overlay và xác nhận FRONT

Chạy `UR3_kiem_tra_front_bat_lai.py` với hai script bước 08 và 09 cùng thư mục. Ảnh tổng hợp lấy hai góc tại bốn mẫu ghép quanh lần DIRECT quay lại FRONT, ưu tiên overlay trùng stamp và hiển thị độ lệch nếu dùng mẫu gần nhất. Phép phát lại so DIRECT và FADE300 có hoặc không yêu cầu hai mẫu FRONT liên tiếp. Nếu BACK mất dữ liệu, thuật toán dùng FRONT ngay khi FRONT hợp lệ. So đỉnh dịch chuyển trên cùng cửa sổ thời gian và số mili giây chờ thêm. Tệp đầu ra là `11_overlay_front_bat_lai.png` và `11_xac_nhan_front_hai_mau.txt`.

### Kết quả bước 11 trên bag thật

DIRECT quay lại FRONT lúc 25,513 giây tính từ mẫu ghép đầu. Cả bốn phương án có 188/188 cặp hợp lệ và hai lần đổi nguồn. Tại cửa sổ chung 600 ms, đỉnh lần lượt là 97,3 mm với DIRECT, 84,5 mm với DIRECT + xác nhận hai mẫu, 116,0 mm với FADE300 và 84,5 mm với FADE300 + xác nhận hai mẫu. Xác nhận hai mẫu giữ BACK thêm 159,7 ms. Khi tính 600 ms từ sự kiện chuyển thực tế, đỉnh của DIRECT + xác nhận là 53,2 mm, của FADE300 + xác nhận là 72,1 mm.

Ảnh overlay trước và sau lúc FRONT bắt lại trùng stamp với khung xương trong từng camera. Ở 25,362 giây, FRONT thiếu tọa độ 3D ID 16 trong khi BACK có. FRONT báo 3D hợp lệ tại 25,513, 25,673 và 25,803 giây. Trong hai ảnh bắt lại đầu, dấu 2D nằm gần cổ tay hướng về bàn robot, không đủ bằng chứng kết luận có điểm 2D bắt sai. Bag 05 chứa overlay và khung xương, không có ảnh depth thô để kiểm chứng điểm depth tại sự kiện. Chưa kết luận quy tắc hai mẫu là cấu hình mặc định từ một sự kiện.

## Bước 12 — lượt ghi ba chu kỳ

Bag `12_ba_chu_ky_che_khuat_20261214_192639` dài 69,429 giây, 3,2 GiB. Có đủ tám topic overlay, depth, camera info và khung xương. Số bản tin khung xương FRONT/BACK là 481/486, ảnh depth 1.716/1.834 và overlay 473/485. Bag nằm trên máy lab trong `~/ur3_experiment_data/bao_cao_20261214`.

Chạy `UR3_kiem_tra_ba_chu_ky.py` cùng ba script trước để tìm các đoạn chỉ BACK có ID 16 kéo dài từ một giây, trích ảnh đối chiếu và so DIRECT với xác nhận hai mẫu trong cùng cửa sổ 600 ms tại mỗi lần bắt lại. Một đoạn chỉ BACK là ứng viên che khuất tới khi xác nhận trên overlay. Dữ liệu đủ topic chưa đảm bảo cả ba chu kỳ hoàn tất.

### Kiểm tra lần FRONT bắt lại trong bag 12

Trong 466 cặp ghép, FRONT hợp lệ 276, BACK hợp lệ 386. BACK bù 153 cặp FRONT thiếu, nâng độ phủ từ 59,2% lên 92,1% (429/466). Cả hai nguồn thiếu ở 37 cặp. Năm đoạn BACK kéo dài ít nhất một giây đều có mẫu MISSING ngay sau đoạn. Chúng dẫn tới ba mốc FRONT có lại khác nhau là 20,734, 37,017 và 56,833 giây từ cặp ghép đầu tiên. Cả ba mốc cũng có bước BACK → FRONT liền kề với một mẫu BACK hợp lệ xuất hiện sau khoảng gián đoạn. Khoảng 0,604–5,135 giây tính từ cuối từng đoạn dài có lẫn mẫu BACK và MISSING, không phải khoảng mất đồng thời liên tục.

Bước 13 đo ba mốc này trên cửa sổ chung 600 ms bằng `UR3_so_sanh_ba_lan_front_bat_lai.py`. Thống kê từng lần riêng, ưu tiên xác minh ba mốc trên overlay trước khi khái quát.

### Kết quả ba mốc bắt lại trong bag 12

Tại 20,734 / 37,017 / 56,833 giây, đỉnh chung 600 ms của DIRECT lần lượt là 1.489,8 / 1.558,8 / 1.517,0 mm. CONFIRM2 cho 1.602,0 / 1.464,8 / 1.517,0 mm và chờ thêm 130,5 / 145,8 / 128,5 ms. Cả hai quy tắc có 5/5 cặp mỗi cửa sổ.

Hai điểm ID 16 trong cùng cặp ngay tại ba mốc cách nhau 1.671,0 / 1.555,4 / 1.388,0 mm. Chênh lệch dấu thời gian tương ứng 22,8 / 62,8 / 10,1 ms. Thành phần FRONT trừ BACK theo X cùng âm, từ −1.382,7 đến −1.095,2 mm. Mức lệch đã xuất hiện giữa hai đầu vào, cần chẩn đoán định danh khớp, depth và đổi hệ trước khi chọn bộ lọc. Phép kiểm tra này không xác định camera nào gần vị trí thật hơn.

Bước 14 đọc ID 15, ID 16 và ROI depth trùng stamp ở ba mốc và mẫu kế tiếp. Chạy `UR3_chan_doan_lech_hai_camera.py` cùng các script trước. Khoảng cách khi ghép chéo chỉ dùng làm dấu hiệu để đối chiếu với overlay.

### Bằng chứng từ overlay và ảnh depth trùng dấu thời gian

Ba ảnh `13_overlay_front_bat_lai_01.webp` đến `03.webp` cho thấy FRONT đánh dấu khung xương theo người đang dang tay. Trong cột BACK, phần lớn dấu khớp tụ trên cụm thiết bị phía sau bàn, lệch khỏi thân người đứng rõ ở bên phải. BACK vẫn xuất một số điểm 3D hợp lệ về định dạng tại các khung này. Vì vậy, dùng trạng thái hợp lệ 3D hoặc xác nhận hai mẫu liên tiếp chưa đủ để bảo đảm đúng người hay đúng khớp.

Toàn bag 12, 233/466 cặp cùng có ID 16, độ lệch trung vị 1.340,9 mm và P90 1.411,8 mm. BACK ID 15 tại 20,734 → 20,864 s đổi Z 3,494 → 2,216 m, trong khi pixel đổi từ (309,154) sang (304,152). ROI có depth hợp lệ ở cả hai mẫu, nhưng ảnh cho thấy chuỗi khớp BACK cần được kiểm tra lại ở mức nhận dạng người trong ảnh. Một số cặp ghép chéo có sai biệt 71,6–78,9 mm là bằng chứng cục bộ về các điểm gần nhau, chưa đủ để đổi nhãn cố định. Bộ lọc theo thời gian và đổi nguồn chỉ nên được đánh giá tiếp sau khi kiểm tra độ tin cậy của đầu vào.

Phép thử kế tiếp: kiểm tra BACK với một người ở vùng nhìn chung rộng, cách cụm thiết bị, toàn thân nằm trong ảnh. Sau đó thử lại gần tư thế của bag 12. Đối chiếu overlay của hai điều kiện trước khi thu thêm các chu kỳ che khuất.

## Đối chứng một người và kiểm tra depth FRONT

- Bag `15_kiem_tra_mot_nguoi_20261214_194749`: 128 cặp, 87 cặp cùng hợp lệ ID 16. Khoảng cách 3D trung vị 27,1 mm, P90 357,7 mm, cực đại 1.326,9 mm ở 8,449 s. Hai ảnh vẫn cho thấy overlay bám cùng người đứng ở mẫu lớn nhất. Từ 6,053 đến 8,449 s, Z gốc FRONT tăng 2,095 → 3,455 m, Z gốc BACK đổi 2,166 → 2,115 m. Bag 15 không chứa ảnh depth thô để kiểm chứng vùng đo của mẫu này. Ảnh `15_overlay_cap_lech_lon.webp` dùng so sánh các mẫu.
- Bag `16_kiem_tra_depth_front_20261214_200039`: 19,341 s, đủ tám topic, với 446/477 ảnh depth FRONT/BACK. Có đủ ID 16 ở 124/124 cặp đã ghép. Khoảng cách 3D trung vị 31,0 mm, P90 53,4 mm. Trong hệ quang học FRONT, |dZ| trung vị 17,2 mm, P90 36,7 mm, lớn nhất 48,2 mm. Ba cặp depth kiểm tra trùng dấu thời gian và đều có ROI 25/25 hợp lệ ở hai phía. Overlay tại 5,369, 14,698 và 18,404 s cùng bám người đứng, nhãn 16 nằm gần cổ tay hướng về bàn. BACK vẫn thấy người ngồi phía sau trong các ảnh này. Bag 16 là đối chứng hai góc nhìn rõ của phiên này, không chẩn đoán nguyên nhân lỗi của mẫu 8,449 s ở bag 15. Ảnh `16_overlay_depth_front.webp` dùng minh họa.
- Thử tiếp một chu kỳ ngắn hai góc cùng thấy → chỉ FRONT bị che → cả hai cùng thấy. Dùng lại vùng đứng của bag 16, giữ tư thế ổn định ở đầu và cuối. Ghi đủ tám luồng để đối chiếu chất lượng đầu vào khi bị che và lúc bắt lại.

## Bước 17 — một chu kỳ che khuất có đối chứng

Bag `17_mot_chu_ky_che_khuat_20261214_200600` dài 34,420 s, 1,5 GiB và có 4.254 bản tin. Có đủ tám topic, gồm 227/238 bản tin khung xương, 227/238 overlay và 805/857 ảnh depth FRONT/BACK.

Chạy `UR3_kiem_tra_mot_chu_ky_bag17.py` cùng các script trước. Kịch bản bố trí 0–8 s nhìn rõ, 8–16 s che FRONT và từ 16 s mở lại. Script tìm đoạn BACK có ID 16 liên tục trong khi FRONT thiếu và đối chiếu các mốc tìm được với overlay. Báo cáo có số cặp thiếu ở từng phía, chênh stamp và thống kê depth tại các mẫu được chọn. Tệp đầu ra là `17_kiem_tra_mot_chu_ky.txt` và `17_overlay_che_va_bat_lai.png`.

### Kết quả định lượng trên bag 17

Ghép một đối một trong 100 ms được 223 cặp. FRONT có tọa độ ID 16 ở 182/223 cặp (81,6%). BACK có tọa độ ở cả 223 cặp và bù đủ 41 cặp FRONT thiếu. Đoạn FRONT thiếu liên tục dài nhất kéo từ 15,171 đến 20,978 s (5,807 s, 40 cặp). FRONT có tọa độ lại ở chính cặp tiếp theo tại 21,115 s. Các mốc tính từ cặp ghép đầu, căn theo dấu thời gian FRONT. Các khoảng 0–8 s, 8–16 s và từ 16 s là mốc dự kiến của thao tác.

| Mẫu | Thời điểm (s) | Lệch dấu thời gian (ms) | Khoảng cách ID 16 trong hệ chung (mm) |
|---|---:|---:|---:|
| Đối chứng | 3,984 | 14,3 | 23,5 |
| Chỉ BACK có tọa độ | 17,918 | 15,0 | — |
| Ngay trước khi FRONT có lại | 20,978 | 19,2 | — |
| FRONT có lại | 21,115 | 7,7 | 37,1 |
| Mẫu tiếp theo | 21,282 | 1,0 | 34,8 |

Ở các mẫu trong bảng, tất cả phép kiểm tra có tọa độ cổ tay đều tìm được depth và CameraInfo cùng dấu thời gian, với 25/25 pixel depth hợp lệ trong ROI. Cần đối chiếu overlay để xác nhận đúng người, đúng cổ tay và thao tác che.

| Quy tắc phát lại | Chờ thêm khi quay về FRONT (ms) | Bước dịch chuyển đầu (mm) | Đỉnh trong cửa sổ chung 600 ms (mm) |
|---|---:|---:|---:|
| DIRECT | 0 | 25,6 | 73,7 |
| DIRECT + xác nhận hai mẫu | 166,5 | 28,1 | 73,7 |
| FADE300 | 0 | 11,7 | 73,7 |
| FADE300 + xác nhận hai mẫu | 166,5 | 15,6 | 73,7 |

Cả bốn quy tắc giữ tọa độ ở 223/223 cặp. FADE300 giảm bước đầu ở lần quay về này, còn đỉnh 600 ms giữ ở 73,7 mm. Quy tắc xác nhận hai mẫu chờ thêm 166,5 ms và cho cùng đỉnh 600 ms. Đây là kết quả của một lần quay về được chọn trong bag 17.

### Đối chiếu với overlay của bag 17

Ảnh `17_overlay_che_va_bat_lai.webp` có năm cặp khung. Overlay trùng dấu thời gian với bản tin khung xương ở từng camera trong các mẫu này.

| Thời điểm (s) | Quan sát |
|---|---|
| 3,984 | Hai khung xương bám cùng người đứng. ID 16 nằm gần cổ tay hướng về bàn. |
| 17,918 | FRONT thiếu tọa độ 3D ID 16. BACK tiếp tục bám người đứng và vẽ ID 16 gần cổ tay. |
| 20,978 | FRONT vẽ nhãn 16 gần cổ tay trên overlay, trong khi bản tin 3D vẫn thiếu điểm này. BACK tiếp tục có tọa độ. |
| 21,115 và 21,282 | Hai camera tiếp tục bám cùng người đứng và đều có tọa độ ID 16. Khoảng cách 3D giữa hai phía là 37,1 mm và 34,8 mm. |

Các khung đã kiểm tra cho thấy BACK giữ đúng đối tượng trong đoạn FRONT thiếu và khi FRONT quay lại. Thống kê 41 cặp bù đo độ phủ của bản tin. Ảnh minh họa kiểm tra trực quan những mẫu được trích.

Ở 20,978 s, nhãn overlay 2D cho thấy khớp vượt điều kiện hiển thị. Phép dựng 3D còn kiểm tra `visibility`, `presence` và chất lượng vùng depth. Bag 17 thiếu `pose2d/landmarks_json`, nên chưa tách được nguyên nhân tại mẫu này. Hai topic landmarks JSON của FRONT/BACK cần được ghi khi đo hợp nhất theo độ tin cậy.

## Bước 18 — so chọn nguồn với trung bình cộng

Chạy `UR3_so_sanh_trung_binh_bag17.py` tại gốc repo với các script trước trong cùng thư mục. So trên đúng các cặp đã ghép của bag 17. Phương án trung bình dùng nguồn duy nhất còn hợp lệ khi một bên thiếu. Phương án có ngưỡng dùng quy tắc hiện có của gói `ur3_human_fusion`: lấy trung bình khi hai điểm cách nhau tối đa 200 mm, ưu tiên FRONT khi vượt ngưỡng. Tệp đầu ra `18_so_sanh_trung_binh_bag17.txt` ghi độ phủ, thống kê dịch chuyển cả lượt và đỉnh trong cửa sổ 600 ms quanh mốc FRONT quay về.

### Kết quả bước 18 trên bag 17

Hai camera cùng có ID 16 ở 182/223 cặp. Khoảng cách trong `base_link` ở 182 cặp này có trung vị 26,9 mm, P90 40,1 mm. Có 2/182 cặp vượt 200 mm. Cả ba cách phát lại đều có 223/223 cặp có tọa độ. Phép đo cả lượt có 221 bước đạt điều kiện thời gian và cửa sổ 600 ms từ mốc 21,115 s có bốn bước.

| Phương án | Trung vị bước cả lượt (mm) | P90 cả lượt (mm) | Bước tại 21,115 s (mm) | Đỉnh trong 600 ms (mm) |
|---|---:|---:|---:|---:|
| DIRECT | 6,8 | 37,3 | 25,6 | 73,7 |
| Trung bình cộng | 5,6 | 36,6 | 33,3 | 58,5 |
| Trung bình có ngưỡng 200 mm | 5,6 | 36,6 | 33,3 | 58,5 |

Hai cách lấy trung bình giảm đỉnh 15,2 mm (20,6%) và làm bước tại mốc đổi nguồn tăng 7,7 mm ở sự kiện được chọn. Các giá trị làm tròn trùng nhau giữa hai cách trung bình, dù quy tắc vượt ngưỡng vẫn cho đầu ra khác khi áp dụng. Chưa có tọa độ cổ tay tham chiếu để suy ra độ chính xác tuyệt đối.

## Bước 19 — xem hai cặp vượt ngưỡng trên bag 17

Chạy `UR3_kiem_tra_cap_vuot_nguong_bag17.py` để xem các cặp có ID 16 ở cả hai nguồn nhưng cách nhau trên 200 mm. Báo cáo lấy mẫu ngay trước và sau mỗi cặp vượt ngưỡng, đọc ROI depth trùng stamp và so các bước dịch chuyển cục bộ. Kết quả nằm trong `19_cap_vuot_nguong_bag17.txt` và `19_overlay_cap_vuot_nguong_bag17.png`. Xem vị trí ID 16 và người được theo dõi trong từng góc trước khi quyết định có dùng phép trung bình tại các cặp này.

### Kết quả bước 19 trên bag 17

| Thời điểm (s) | Lệch dấu thời gian (ms) | Khoảng cách ID 16 trong hệ chung (mm) | ROI FRONT | ROI BACK |
|---|---:|---:|---|---|
| 14,852 | 18,0 | 571,1 | 21/25 hợp lệ, P10–P90 1,685–1,774 m | 23/25 hợp lệ, P10–P90 2,374–2,408 m |
| 15,014 | 15,2 | 581,1 | 17/25 hợp lệ, P10–P90 1,682–2,527 m | 25/25 hợp lệ, P10–P90 2,382–2,406 m |

Ảnh depth và CameraInfo cùng dấu thời gian ở hai camera cho cả hai cặp. FRONT thiếu ID 16 ở mẫu ngay trước (14,716 s) và ngay sau (15,171 s). Hai cặp lệch thuộc khoảng đầu lượt che, trước lần FRONT bắt lại lúc 21,115 s. Tại 15,014 s, độ rộng P10–P90 trong ROI là 845 mm ở FRONT và 24 mm ở BACK. Các độ sâu này nằm trong hệ quang học riêng của từng camera. Tính khoảng cách giữa camera sau khi đổi hai điểm sang `base_link`.

| Bước dịch chuyển | BACK riêng | Trung bình cộng | Trung bình có ngưỡng 200 mm |
|---|---:|---:|---:|
| 14,716 → 14,852 s | 25,8 mm | 283,2 mm | 568,2 mm |
| 14,852 → 15,014 s | 13,3 mm | 12,7 mm | 18,5 mm |
| 15,014 → 15,171 s | 8,0 mm | 292,5 mm | 583,0 mm |

Tại hai cặp vượt ngưỡng, quy tắc có ngưỡng dùng FRONT. Mẫu trước và mẫu sau chỉ có BACK, nên đầu ra chuyển BACK → FRONT → BACK. Chuỗi BACK có tọa độ ổn định hơn trong bốn mẫu này. Cần đối chiếu `19_overlay_cap_vuot_nguong_bag17.png` để kiểm tra điểm 2D nằm trên đối tượng nào và vùng depth tương ứng với bề mặt nào. Các phép đo ở đây đánh giá độ liên tục và sự nhất quán giữa hai góc.

### Đối chiếu overlay ở hai cặp vượt ngưỡng

Trong `19_overlay_cap_vuot_nguong_bag17.webp`, cả bốn khung của mỗi camera bám người đứng. Ở 14,852 s và 15,014 s, ID 16 phía FRONT nằm gần vùng tay chồng lên đầu trong ảnh, trong khi phía BACK vẽ ID 16 ở đầu cẳng tay đưa ra ngoài. Hình chiếu FRONT có ít khoảng cách giữa tay và đầu nên phép lấy depth tại đây cần được kiểm tra theo bề mặt. Độ phân tán ROI của FRONT tại 15,014 s củng cố nghi vấn lấy độ sâu từ nhiều bề mặt. Từ overlay và ROI hiện có chưa xác định được bề mặt đã cung cấp độ sâu cho tọa độ FRONT. Hai camera bám cùng người trong các khung này, khác với ví dụ mất định danh đối tượng của bag 12.

## Bước 20 — thu điểm tin cậy của cả hai camera

Chạy `UR3_ghi_bag20_do_tin_cay.sh` ở terminal kiểm tra khi hai camera và các node pose đang chạy. Script kiểm tra 10 topic rồi chờ 10 giây trước khi ghi 35 giây. Dùng tư thế của bag 17. Trong 0–10 s từ lúc bắt đầu ghi, để hai camera thấy cổ tay trái. Trong 10–20 s, xoay người để FRONT bị che trong khi BACK còn thấy cổ tay. Trong 20–35 s, quay lại và giữ tay trong vùng nhìn chung.

Ngoài tám luồng của bag 17, bag 20 ghi `/kinect_front/pose2d/landmarks_json` và `/kinect_back/pose2d/landmarks_json`. Bản tin JSON có tọa độ ảnh, `visibility`, `presence` và dấu thời gian gốc, dùng để ghép với khung xương 3D cùng camera. Sau lượt ghi, kiểm tra số bản tin của cả hai luồng JSON trong kết quả `ros2 bag info`.

Sau khi bag 20 đóng, chạy `UR3_so_sanh_do_tin_cay_bag20.py` từ gốc repo với các script trước cùng thư mục. Mỗi camera ghép `landmarks_json` và khung xương theo dấu thời gian gốc trùng khớp. Hai khung xương ghép một đối một trong 100 ms sau khi đổi hệ như các bước trước. Phép thử tính điểm `visibility × presence` cho ID 16 rồi so FRONT ưu tiên, chọn camera điểm cao hơn, trung bình cộng và trung bình có trọng số. Khi một camera có tọa độ 3D thì giữ nguồn đó. Nếu hai tọa độ cùng có nhưng không đủ điểm tin cậy, phép chọn quay về FRONT ưu tiên và phép trọng số quay về trung bình cộng. Báo cáo thống kê độ phủ, độ liên tục và điểm tin cậy ở các cặp lệch trên 200 mm. Điểm này đo nhận dạng 2D; chất lượng độ sâu được kiểm tra riêng.

### Lượt ghi bag 20 hoàn tất

Lượt đầu bị dừng ở trạng thái `T` trước khi xuất tệp MCAP. Thêm `--foreground` cho `timeout` trong file Bash và chạy lại thành công. Bag `20_che_khuat_co_do_tin_cay_20261214_202825` được ghi từ 20:28:36 đến 20:29:10 ngày 14/12, dài 33,996 s, dung lượng 1,5 GiB, 4.653 bản tin. Recorder đóng bình thường và cả 10 topic đều có bản tin.

| Luồng | FRONT | BACK |
|---|---:|---:|
| CameraInfo | 775 | 846 |
| Ảnh depth | 784 | 854 |
| Khung xương 3D | 230 | 235 |
| Landmarks JSON | 230 | 236 |
| Overlay | 229 | 234 |

Hai luồng Landmarks JSON có đủ dữ liệu để tiến hành kiểm tra ghép theo dấu thời gian. Kiểm tra riêng tỷ lệ ghép cùng stamp với ID 16 trước khi diễn giải chất lượng hợp nhất.

### So sánh theo độ tin cậy 2D trên bag 20

Có 225 cặp trong 100 ms. Cùng có ID 16 ở 155 cặp, cả 155 cặp đều ghép được hai điểm tin cậy theo dấu thời gian trong từng camera. Số bản tin lỗi schema, frame hoặc dấu thời gian là 0/0. Có 210/225 cặp có ít nhất một tọa độ (93,3%), với 204 bước dịch chuyển đủ điều kiện đo cho mỗi phương án. Phép thử chưa tìm được mốc quay lại FRONT liền kề đáp ứng tiêu chí sau đoạn chỉ BACK dài nhất, nên bảng thống kê cả lượt.

| Phương án | Trung vị bước (mm) | P90 (mm) | Lớn nhất (mm) |
|---|---:|---:|---:|
| DIRECT | 82,0 | 490,7 | 3.617,0 |
| Trung bình cộng | 77,5 | 584,4 | 3.617,0 |
| Chọn điểm 2D cao hơn | 59,4 | 409,3 | 3.617,0 |
| Trung bình theo điểm 2D | 82,3 | 584,4 | 3.617,0 |

Có 72/155 cặp đồng thời có tọa độ nhưng lệch trên 200 mm (46,5%). Hai cặp lệch lớn nhất ở 4,435 s và 30,770 s lần lượt cách nhau 4.023,6 mm và 4.004,4 mm. Trong năm cặp lệch lớn nhất, điểm FRONT đều cao hơn BACK. Hợp nhất có trọng số từ điểm 2D cần được đánh giá cùng mức đồng nhất đối tượng, độ tin cậy depth và chất lượng đổi hệ. Các số liệu bước dịch chuyển chỉ đo độ liên tục.

## Bước 21 — chẩn đoán các cặp lệch lớn của bag 20

Script `UR3_chan_doan_cap_lech_bag20.py` chọn một cặp đối chứng có hai điểm gần nhau, cặp lệch lớn nhất mỗi nửa bag và hai mẫu tạo bước DIRECT lớn nhất. Tại các mốc này, đọc overlay, depth và CameraInfo cùng dấu thời gian trong từng camera, so hai cổ tay, hai vai và hai hông trong `base_link` và giữ lại điểm tin cậy 2D. Kiểm tra xem sai lệch tập trung ở cổ tay hay xuất hiện trên cả thân người. Kết quả gồm báo cáo `*_chan_doan_cap_lech.txt` và ảnh `21_overlay_cap_lech_bag20.png`.

### Kết quả chẩn đoán bước 21 trên bag 20

| Mốc (s) | Chênh dấu thời gian (ms) | Lệch cổ tay trái (mm) | Lệch vai và hông cùng nhãn có tọa độ (mm) |
|---|---:|---:|---:|
| 3,191 | 62,3 | Thiếu ID 16 phía BACK | Hai vai 3.582,8 và 3.837,8 |
| 4,435 | 59,3 | 4.023,6 | Vai ID 12 3.676,2, hai hông 3.275,3 và 3.275,2 |
| 12,962 | 58,1 | 56,4 | Hai vai 207,9 và 36,4, hai hông 314,6 và 191,4 |
| 30,770 | 52,4 | 4.004,4 | Vai ID 12 3.772,8, hai hông 3.284,2 và 3.366,5 |

Bước DIRECT lớn nhất 3.617,0 mm xảy ra từ 3,061 s (chỉ BACK có ID 16) tới 3,191 s (chỉ FRONT có ID 16). Các phương án hợp nhất đều dùng nguồn duy nhất còn tọa độ ở mỗi đầu của bước, nên giá trị lớn nhất giống nhau. Ở 4,435 s và 30,770 s, cả vai và hông lệch hơn 3 m, cùng lúc cổ tay trái lệch khoảng 4 m. Chênh lệch xuất hiện ở cả cổ tay, vai và hông trong cùng cặp.

Ảnh depth và CameraInfo trùng dấu thời gian tại các mẫu được đo. ROI cổ tay tại 4,435 s có 23/25 và 24/25 pixel hợp lệ phía FRONT và BACK. Khoảng P10–P90 lần lượt 3,860–3,876 m và 3,944–3,990 m trong hệ quang học riêng. Tại đối chứng 12,962 s, hai cổ tay trái cách 56,4 mm nhưng ba trong bốn khớp vai/hông vẫn lệch 191,4–314,6 mm. Xác nhận danh tính hai khung xương cần đối chiếu cả thân người. Cần xem `21_overlay_cap_lech_bag20.png` để xác định vật hoặc người được gán khung xương trong từng camera và đối chiếu tình trạng đổi hệ nếu hai góc đang bám cùng đối tượng.

### Xác nhận trên overlay bước 21

Ba hàng 3,061 s, 3,191 s và 4,435 s được người thao tác xác nhận bắt sai người. Ở các hàng này, dấu khung xương bám vào khu bàn phía sau trong những góc có phát hiện. Hàng 30,770 s cũng cho thấy dấu khớp trở về khu bàn. Ở 12,962 s, hai góc cùng vẽ khung xương trên người thử đang đứng. Lượt bag 20 lưu bằng chứng về nguy cơ bắt nhầm người cùng với dữ liệu điểm tin cậy 2D. Thống kê toàn lượt bao gồm các mẫu này nên kết quả chỉ mô tả đầu ra phát lại của lượt đó.

## Bước 22 — thử giới hạn vùng thao tác trên bag 20

Script `UR3_thu_loc_vung_bag20.py` lấy trung vị tọa độ y chuẩn hóa của ít nhất hai điểm vai hoặc hông đạt ngưỡng `visibility` 0,55 và `presence` 0,50 trong cùng bản tin 2D. Phép thử đầu tiên giữ tọa độ 3D của ID 16 khi `y >= 0,46` ở cả hai camera, với y tăng từ cạnh trên của ảnh về cạnh dưới. Giới hạn này ước lượng từ overlay của bag 20 nhằm tách khu bàn phía sau với vùng người đứng trong các khung đã quan sát. So trước/sau về độ phủ, số cặp lệch trên 200 mm và bước DIRECT lớn nhất, sau đó tính bốn cách hợp nhất trên các mẫu còn đủ dữ liệu. Kiểm tra năm mốc đã quan sát và lưu kết quả vào `22_thu_loc_vung_bag20.txt`. Đây là thử nghiệm hồi cứu theo bố trí camera hiện tại.

### Kết quả khi áp cùng giới hạn 0,46

Sau lọc còn 127/225 cặp có tọa độ. FRONT giữ 127 mẫu và BACK giữ 0/191 mẫu có tọa độ 3D. Không còn cặp có hai nguồn, nên tỷ lệ lệch trên 200 mm có mẫu số bằng 0 và phép so trọng số chưa thực hiện được. Bước DIRECT lớn nhất giảm từ 3.617,0 xuống 1.569,1 mm. Giá trị sau lọc thuộc chuỗi chỉ còn FRONT.

Ở mẫu đúng người 12,962 s, y thân FRONT/BACK là 0,658/0,443. Các mẫu tại bàn phía sau có y thân BACK 0,250–0,274. Giữ giới hạn FRONT 0,46 và thử giới hạn riêng BACK 0,36, nằm giữa các mốc đã kiểm tra trên ảnh. Script nhận hai giới hạn bằng `--front-min-y 0.46 --back-min-y 0.36`. Đo lại số cặp hai nguồn, số cặp lệch và bước DIRECT lớn nhất. Các giới hạn được chọn theo những mẫu đã xem của bag 20.

### Kết quả với giới hạn riêng FRONT 0,46 và BACK 0,36

Phép lọc giữ mẫu cả hai camera tại 12,962 s, đồng thời loại các tọa độ ở bốn mốc thuộc khu bàn (3,061, 3,191, 4,435 và 30,770 s). Có ít nhất một tọa độ ở 144/225 cặp (64,0%) và đủ hai nguồn ở 127 cặp, so với 210/225 và 155 trước lọc. Dùng được hai điểm tin cậy ở 127/127 cặp hai nguồn. Số cặp lệch trên 200 mm giảm từ 72/155 xuống 44/127, tương ứng 46,5% và 34,6% trong các tập hai nguồn. Hai tỷ lệ dùng các tập mẫu khác nhau.

| Phương án sau lọc vùng | Trung vị bước (mm) | P90 (mm) | Lớn nhất (mm) |
|---|---:|---:|---:|
| DIRECT | 81,3 | 479,0 | 1.569,1 |
| Trung bình cộng | 49,8 | 247,4 | 784,7 |
| Chọn điểm 2D cao hơn | 35,9 | 400,1 | 909,4 |
| Trung bình theo điểm 2D | 50,1 | 250,0 | 754,6 |

Cả bốn phương án có tọa độ ở 144/225 cặp và 143 bước đủ điều kiện. Hai phép trung bình có P90 gần nhau. Trung bình trọng số giảm đỉnh 30,1 mm so với trung bình cộng nhưng có P90 lớn hơn 2,6 mm trên lượt này. Các thống kê đo độ liên tục, còn vị trí tham chiếu của cổ tay theo thời gian chưa được đo.

## Bước 23 — chẩn đoán sai lệch còn lại sau lọc vùng

Cặp còn lệch lớn nhất tại 11,002 s có hai cổ tay ID 16 cách nhau 1.616,2 mm, với điểm tin cậy 2D FRONT 0,789 và BACK 0,852. Dùng `UR3_chan_doan_sau_loc_bag20.py` để trích ba cặp lệch lớn nhất sau lọc và hai mẫu tạo bước DIRECT lớn nhất sau lọc. Đối chiếu overlay, ROI depth, vai và hông. Kết quả trong `23_chan_doan_sau_loc_bag20.txt` và `23_overlay_sau_loc_bag20.png`.

### Kết quả bước 23 trên bag 20

| Mốc (s) | Lệch dấu thời gian (ms) | Lệch ID 16–16 (mm) | Z gốc FRONT (m) | Z gốc BACK (m) |
|---|---:|---:|---:|---:|
| 8,972 | 13,2 | 885,4 | 2,090 | 2,540 |
| 10,856 | 3,7 | 229,0 | 1,947 | 2,541 |
| 11,002 | 12,4 | 1.616,2 | 3,460 | 2,542 |
| 11,924 | 28,1 | 870,1 | 2,138 | 2,322 |

Bước DIRECT lớn nhất sau lọc (1.569,1 mm) xảy ra giữa 10,856 và 11,002 s khi cả hai camera qua lọc vùng và DIRECT dùng FRONT ở hai đầu. Trong 146 ms, pixel ID 16 FRONT đổi từ (207,256) sang (197,264), Z gốc tăng 1,513 m và điểm tin cậy 2D đổi từ 0,792 sang 0,789. BACK giữ pixel (334,168), Z gốc chỉ tăng 1 mm. Cả hai mẫu FRONT có ROI depth trùng stamp với 25/25 pixel hữu dụng, độ rộng P10–P90 lần lượt 26 mm và 25 mm. Kết quả phù hợp với khả năng vùng lấy mẫu FRONT chuyển sang một bề mặt sâu hơn. Cần xem overlay để xác định vị trí 2D tại hai mẫu.

Sai biệt giữa hai camera ở hai vai và hai hông đều xấp xỉ 111–292 mm ở 10,856–11,002 s. Ở 8,972 s, sai biệt vai ID 11 đạt 1.737,5 mm. Hai mốc 8,972 và 11,924 s có khoảng cách FRONT ID 16 tới BACK ID 15 lần lượt 301,0 và 226,4 mm, nhỏ hơn khoảng cách ID 16–16 tại cùng mốc. Kiểm tra định danh trái/phải trên overlay trước khi kết luận về nhãn. Ảnh đối chiếu `23_overlay_sau_loc_bag20.png` chứa bốn cặp trong bảng.

### Đối chiếu ảnh sau lọc vùng

Ảnh `23_overlay_sau_loc_bag20.webp` cho thấy cả hai góc bám người đứng ở bốn mốc đã trích. Ở 10,856 và 11,002 s, ID 16 phía FRONT nằm dọc vùng cẳng tay dang ra và gần rìa tay. Ở BACK, ID 16 nằm sát cổ tay với vị trí gần như giữ nguyên. Hai ảnh FRONT có tư thế gần nhau, trong khi vùng depth trùng dấu thời gian chuyển từ khoảng 1,95 m sang khoảng 3,46 m. Các dấu hiệu phù hợp với lấy nhầm bề mặt depth gần vị trí 2D. Overlay giúp định vị hình chiếu khớp, còn việc xác định bề mặt thực cần ảnh depth tại vị trí này và tọa độ tham chiếu.

## Bước 24 — kiểm tra tính liên tục 3D trước khi hợp nhất

Chạy `UR3_thu_kiem_tra_nhay_3d_bag20.py` để thử phép kiểm tra trên bag 20 sau lọc vùng. Trong lịch sử riêng mỗi camera, đánh dấu mẫu nhảy trên 400 mm so với mẫu gần nhất trong tối đa 300 ms. Nếu hai nguồn cách nhau trên 200 mm, chỉ dùng nguồn còn liên tục khi nguồn kia có bước nhảy. Các trường hợp bất đồng chưa đủ căn cứ chọn nguồn được trả thiếu tọa độ. Nếu hai nguồn gần nhau và đều qua kiểm tra bước nhảy, giữ phép trung bình theo điểm 2D. Lưu vào `24_thu_kiem_tra_nhay_3d_bag20.txt`, so độ phủ và độ dịch chuyển trên cả lượt, đồng thời so trên giao các bước còn đủ tọa độ ở hai phương án. Báo cáo in riêng các mẫu quanh 11,002 s. Ngưỡng 400 mm là giá trị thử hồi cứu theo bag 20.

### Kết quả phép kiểm tra 3D trên bag 20

| Phương án | Độ phủ | Số bước | Trung vị (mm) | P90 (mm) | Cực đại (mm) |
|---|---:|---:|---:|---:|---:|
| DIRECT | 144/225 | 143 | 81,3 | 479,0 | 1.569,1 |
| Trọng số 2D | 144/225 | 143 | 50,1 | 250,0 | 754,6 |
| Trọng số 2D + kiểm tra 3D | 111/225 | 93 | 16,3 | 94,6 | 315,4 |

So đúng cùng 93 bước, trọng số 2D cho trung vị 19,3 mm, P90 250,0 mm và cực đại 754,6 mm. Thêm kiểm tra 3D cho trung vị 16,3 mm, P90 94,6 mm và cực đại 315,4 mm. P90 giảm 62,2% trên phần giao về thời điểm. Độ phủ giảm từ 64,0% xuống 49,3%. Có 33 cặp bị đánh dấu bất đồng, ngoài 81 cặp vốn đã thiếu cả hai nguồn sau lọc vùng. Có 11 cặp chọn BACK vì FRONT nhảy. Các ngưỡng được đánh giá hồi cứu trên bag 20.

Tại 10,856 s và 11,002 s, quy tắc dùng BACK khi bước nhảy riêng phía FRONT so với mốc gần nhất đã chấp nhận lần lượt là 500,0 mm và 1.449,9 mm. BACK di chuyển 6,8 mm và 1,4 mm tại hai mốc. Ở 11,136 s, hai nguồn lệch 493,8 mm và lịch sử FRONT hết thời hạn, nên đầu ra thiếu tọa độ theo quy tắc bất đồng. Các số bước nhảy theo từng camera ở đây dùng mốc lịch sử riêng của camera.

## Bước 25 — kiểm tra phép lọc bước nhảy trên bag 17

Chạy `UR3_kiem_chung_nhay_3d_bag17.py` để áp dụng cùng quy tắc 400 mm trong tối đa 300 ms và ngưỡng bất đồng 200 mm trên lượt ghi khác. Bag 17 có tọa độ 3D và ảnh depth nhưng thiếu landmarks JSON, nên phép kiểm tra dùng trung bình cộng làm đầu vào và so với trung bình cộng kèm kiểm tra 3D. Thống kê độ phủ, bước dịch chuyển trên các cặp thời điểm chung, các mẫu 14,852–15,014 s từng lệch lớn và mốc FRONT bắt lại tại 21,115 s. Kết quả lưu vào `25_kiem_chung_nhay_3d_bag17.txt`.

### Kết quả kiểm chứng trên bag 17

Trung bình cộng có tọa độ ở 223/223 cặp, với 221 bước đủ điều kiện (trung vị 5,6 mm, P90 36,6 mm và cực đại 292,5 mm). Thêm kiểm tra 3D giữ 222/223 cặp, với 219 bước (trung vị 5,5 mm, P90 33,7 mm và cực đại 74,1 mm). Một cặp thiếu đầu ra làm mất hai bước liền kề trong thống kê dịch chuyển.

| Phương án trên cùng 219 bước | Trung vị (mm) | P90 (mm) | Cực đại (mm) |
|---|---:|---:|---:|
| Trung bình cộng | 5,5 | 35,8 | 283,2 |
| Trung bình cộng + kiểm tra 3D | 5,5 | 33,7 | 74,1 |

Cực đại trên cùng 219 bước giảm 73,8%. Ở 14,852 s, quy tắc giữ BACK khi FRONT có bước nhảy và hai nguồn lệch 571,1 mm. Ở 15,014 s, FRONT thiếu mốc lịch sử gần và hai nguồn lệch 581,1 mm, nên cặp này trả thiếu tọa độ. Ở 21,115 s, FRONT bắt lại với mức lệch 37,1 mm và quy tắc chấp nhận hai nguồn. Đỉnh bốn bước trong cửa sổ 600 ms kể từ mốc bắt lại bằng 58,5 mm ở cả hai cách.

## Tổng hợp kiểm tra tính liên tục 3D

| Lượt thử | Độ phủ trước → sau | P90 trên các bước chung trước → sau (mm) | Cực đại trên các bước chung trước → sau (mm) |
|---|---|---|---|
| Bag 20, trung bình trọng số sau lọc vùng, 93 bước chung | 144/225 → 111/225 | 250,0 → 94,6 | 754,6 → 315,4 |
| Bag 17, trung bình cộng, 219 bước chung | 223/223 → 222/223 | 35,8 → 33,7 | 283,2 → 74,1 |

Quy tắc giảm bước nhảy ở cả hai lần phát lại. Chi phí độ phủ phụ thuộc mức bất đồng đầu vào: mất 33 cặp ở bag 20 và một cặp ở bag 17. Cửa sổ FRONT bắt lại đã quan sát trên bag 17 giữ nguyên đỉnh 58,5 mm. Bag 17 kiểm tra quy tắc 3D với trung bình cộng. Bag 20 kiểm tra quy tắc sau lọc vùng với trọng số 2D. Các số liệu đánh giá độ liên tục và độ phủ của đầu ra. Độ chính xác 3D cần tọa độ cổ tay tham chiếu, và việc đánh giá tổng quát cần các lượt ghi bổ sung giữ nguyên ngưỡng.
