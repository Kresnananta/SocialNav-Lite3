# Laporan Evaluasi Kuantitatif Akhir: Social Navigation pada DEEP Robotics Jueying Lite 3

Dokumen ini merangkum hasil pengujian fisik **36 trial** (*4 skenario × 3 mode × 3 repetisi*) pada area uji tengah lab (`660 × 300 cm`, kondisi lab nyata yang aktif/ramai) di atas peta SLAM [lab_660x300.yaml](file:///home/kresna/Documents/mobrot-FP/maps/lab_660x300.yaml). Seluruh angka berasal langsung dari eksekusi [social_metrics_evaluator.py](file:///home/kresna/Documents/mobrot-FP/scripts/social_metrics_evaluator.py) terhadap rekaman rosbag di `bags/trials/`, yang tersimpan pada [phase5_metrics.csv](file:///home/kresna/Documents/mobrot-FP/docs/phase5_metrics.csv) dan [phase5_metrics_summary.md](file:///home/kresna/Documents/mobrot-FP/docs/phase5_metrics_summary.md).

---

## 1. Perbandingan dengan Nav2 / `move_base` Default

Robot Lite 3 berjalan di atas **ROS 1 Noetic (`move_base`)**, yang secara fungsi setara dengan **ROS 2 Nav2 default**: keduanya memakai costmap 2D berbasis LiDAR, inflasi lingkaran simetris, global planner Dijkstra/A*, dan local planner optimasi lintasan. Pada eksperimen ini, **Mode A** merepresentasikan perilaku *baseline* tersebut.

| Aspek | Nav2 / `move_base` Default (Mode A) | Sistem Ini (Mode B & Mode C) |
| :--- | :--- | :--- |
| **Persepsi Manusia** | Tidak membedakan manusia vs dinding (hanya titik LiDAR 2D) | **YOLOv8n TensorRT FP16 + ByteTrack + Kalman 3D** (`/social_nav/tracked_persons`) dengan estimasi posisi, kecepatan, dan status diam/bergerak |
| **Costmap** | Lingkaran inflasi simetris (`InflationLayer`) | **`AsymmetricSocialLayer` (C++):** zona *Intimate* `LETHAL` (`≤ 0.45 m`), zona *Personal/Social* Gaussian 2D asimetris memanjang searah gerak manusia, *passing-side bias*, dan *group interaction space* |
| **Kendali Kecepatan** | Mengikuti lintasan terpendek yang layak | **Mode C:** ditambah **Social Force Model (`sfm_velocity_modifier.py`)** dengan gaya tolak berbobot FOV, *time-to-collision* boost, dan gaya tangensial |
| **Guard Keselamatan** | Proteksi tabrakan standar saja | **`cmd_vel_safety_filter.py`:** clamp kecepatan, slew-rate limiter, watchdog `0.30 s`, monitor status sensor, dan *intimate-zone hard-brake* (`< 0.55 m` di depan) |

---

## 2. Konfigurasi Mode & Skenario Uji

| Mode | Arsitektur Kendali | `enable_sfm` | Keterangan |
| :--- | :--- | :---: | :--- |
| **Mode A** | Baseline `move_base` (`baseline_nav.launch`) | N/A | Tanpa `AsymmetricSocialLayer` maupun SFM; `human_tracker_node` aktif pasif untuk pencatatan `d_min` |
| **Mode B** | `AsymmetricSocialLayer` + `cmd_vel_safety_filter` | `false` | Biaya proxemics asimetris pada global & local costmap + guard keselamatan kecepatan |
| **Mode C** | `AsymmetricSocialLayer` + **SFM** + `cmd_vel_safety_filter` | `true` | Costmap sosial asimetris ditambah modifikasi kecepatan *Social Force Model* |

**Skenario Uji (masing-masing 3 repetisi per mode, total 36 trial):**
1. **`head_on`:** Robot berjalan menuju goal sementara 1 relawan berjalan berlawanan arah dari depan.
2. **`head_on_multi`:** Robot berjalan menuju goal sementara ≥ 2 relawan berjalan berlawanan arah dari depan.
3. **`overtaking`:** Robot mengejar dan menyalip relawan yang berjalan lebih lambat searah di depannya.
4. **`crossing_group`:** Robot menghadapi relawan melintas tegak lurus atau kelompok 2 orang berdiri berdekatan.

---

## 3. Tabel Ringkasan Kuantitatif (Mode A vs Mode B vs Mode C)

| Skenario | Mode | Trial | Success Rate | Time-to-Goal (s) | Path Ratio | $d_{\min}$ (m) | Intimate Intrusion (%) | Personal Intrusion (%) | Linear Jerk RMS | Freeze Rate | Collision Rate |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `crossing_group` | `mode_a` | 3 | 100% | 26.82 ± 9.49 | 0.61 ± 0.08 | 0.61 ± 0.08 | 0.0 ± 0.0 | 19.2 ± 11.9 | 5.52 ± 0.03 | 33% | 0% |
| `crossing_group` | `mode_b` | 3 | 100% | **22.05 ± 2.83** | 1.11 ± 0.09 | 1.13 ± 0.39 | 0.0 ± 0.0 | **8.3 ± 13.9** | 6.95 ± 2.53 | 33% | 0% |
| `crossing_group` | `mode_c` | 3 | 100% | 28.81 ± 7.98 | 1.08 ± 0.10 | **1.14 ± 0.58** | 0.0 ± 0.0 | 8.7 ± 12.5 | 8.92 ± 2.93 | **0%** | 0% |
| `head_on` | `mode_a` | 3 | 100% | 21.12 ± 1.99 | 0.76 ± 0.04 | 0.51 ± 0.20 | 0.5 ± 0.8 | 15.9 ± 10.5 | **1.75 ± 0.63** | 0% | **33%** |
| `head_on` | `mode_b` | 3 | 100% | 28.09 ± 6.54 | 2.10 ± 0.28 | **1.17 ± 0.17** | 0.0 ± 0.0 | 15.5 ± 17.7 | 7.21 ± 2.88 | 67% | 0% |
| `head_on` | `mode_c` | 3 | 100% | **20.19 ± 0.76** | 1.53 ± 0.12 | 0.83 ± 0.39 | 0.1 ± 0.2 | **7.2 ± 1.4** | 6.23 ± 1.04 | **0%** | 0% |
| `head_on_multi` | `mode_a` | 3 | 100% | **23.63 ± 6.72** | 1.41 ± 0.25 | 0.50 ± 0.05 | 0.0 ± 0.0 | 39.7 ± 15.0 | **2.43 ± 0.51** | 0% | 0% |
| `head_on_multi` | `mode_b` | 3 | 67% | 27.32 ± 1.00 | **1.26 ± 0.04** | 0.81 ± 0.24 | 0.0 ± 0.0 | 32.2 ± 33.0 | 6.36 ± 0.71 | 0% | 0% |
| `head_on_multi` | `mode_c` | 3 | **100%** | 28.29 ± 4.89 | 2.09 ± 0.25 | **1.26 ± 0.24** | 0.0 ± 0.0 | **23.1 ± 32.7** | 6.37 ± 1.09 | **0%** | 0% |
| `overtaking` | `mode_a` | 3 | 100% | **21.02 ± 8.85** | 0.79 ± 0.25 | 0.89 ± 0.18 | 0.0 ± 0.0 | 6.6 ± 3.1 | **2.88 ± 0.73** | 33% | 0% |
| `overtaking` | `mode_b` | 3 | 100% | 21.15 ± 0.99 | 1.25 ± 0.09 | **1.34 ± 0.33** | 0.0 ± 0.0 | **0.2 ± 0.4** | 5.89 ± 0.92 | **0%** | 0% |
| `overtaking` | `mode_c` | 3 | 33% | 28.44 | 1.36 ± 0.50 | 0.88 ± 0.14 | 0.0 ± 0.0 | 17.8 ± 9.8 | 7.94 ± 0.49 | **0%** | 0% |

---

## 4. Analisis Komparatif

### 4.1 Keselamatan Tabrakan & Kepatuhan Proxemics
* **Zero Collision pada Mode B & C:** Mode A mencatat **33% collision rate** pada skenario `head_on` (`trial_head_on_mode_a_03.bag` mencapai jarak minimum $d_{\min} = 0.29\text{ m}$ dengan intrusi zona *Intimate* `1.5%`). Sebaliknya, **Mode B dan Mode C mencapai `0%` collision** di seluruh 24 trial gabungan.
* **Bukti Paling Jelas pada `head_on_multi`:**
  * Mode A (setara Nav2 default) melewati sangat dekat dengan $d_{\min} = 0.50 \pm 0.05\text{ m}$ dan hampir `40%` waktu di dalam zona *Personal* (`39.7%`).
  * Mode C mengambil lintasan memutar lebih lega (`Path Ratio 2.09` vs `1.41`), meningkatkan $d_{\min}$ menjadi **`1.26 ± 0.24 m`** (**2.5× lebih jauh** dari baseline), dan menurunkan intrusi *Personal* ke **`23.1%`** (`trial_head_on_multi_mode_c_01.bag` bahkan mencapai `d_min = 1.53 m` dan `0.0%` intrusi *Personal*) dengan **`100%` sampai goal (`3/3`)**.
* **Skenario Lain:**
  * Pada `crossing_group`, $d_{\min}$ meningkat hampir 2× lipat (`0.61 m` → `1.13–1.14 m`) dan intrusi *Personal* turun dari `19.2%` ke `8.3–8.7%`.
  * Pada `head_on`, Mode C menekan intrusi *Personal* lebih dari separuh (`15.9%` → `7.2%`) sekaligus tercepat (`20.19 s ± 0.76 s`).
  * Pada `overtaking`, Mode B menjaga jarak terlebar ($d_{\min} = 1.34\text{ m}$, intrusi *Personal* `0.2%`).

### 4.2 Efektivitas Anti-Freeze (Mode C vs Mode A/B)
* **Mode C mencapai `0%` freeze rate di seluruh 12 trial (`0/12`)**, dibandingkan Mode A (`33%` pada `crossing_group` dan `overtaking`) serta Mode B (`67%` pada `head_on` dan `33%` pada `crossing_group`).
* Tambahan gaya tangensial + repulsif **SFM** pada Mode C membantu robot keluar dari situasi ragu-ragu di koridor ramai `3.0 m`.

### 4.3 Trade-off & Keterbatasan Lab Nyata
* **Linear Jerk RMS:** Mode B (`5.89–7.21`) dan Mode C (`6.23–8.92`) memiliki jerk lebih tinggi dibanding Mode A (`1.75–5.52`) akibat replanning global berkala (`1.5 Hz`) dan koreksi SFM dinamis.
* **Trial Belum Selesai dalam `40 s`:** Pada `trial_head_on_multi_mode_b_03.bag` (`6.87 m`), `trial_overtaking_mode_c_01.bag` (`7.41 m`), dan `trial_overtaking_mode_c_03.bag` (`6.88 m`), robot masih aktif bergerak saat batas waktu rekam `40 s` habis sebelum status `SUCCEEDED` terkirim.
* **Arah Menyalip (*Passing Side*):** Karena `AsymmetricSocialLayer` menggunakan *soft cost* (`max_social_cost: 200`), planner sesekali memilih sisi `right` bila kondisi koridor lab lebih lega di kanan.
* **Anomali `Path Ratio < 1.0` pada Mode A:** Nilai `0.56–0.79` berasal dari *drift* `/leg_odom` terhadap koordinat goal `map`.

---

## 5. Visualisasi Lintasan Representatif

* **Head-on (`mode_a` vs `mode_c`):**
  * Mode A (`trial_head_on_mode_a_03.png`, $d_{\min}=0.29\text{ m}$): ![head_on_mode_a_03](phase5_plots/trial_head_on_mode_a_03.png)
  * Mode C (`trial_head_on_mode_c_03.png`, $d_{\min}=0.95\text{ m}$): ![head_on_mode_c_03](phase5_plots/trial_head_on_mode_c_03.png)
* **Multi Head-on (`mode_a` vs `mode_c`):**
  * Mode A (`trial_head_on_multi_mode_a_01.png`, $d_{\min}=0.45\text{ m}$): ![head_on_multi_mode_a_01](phase5_plots/trial_head_on_multi_mode_a_01.png)
  * Mode C (`trial_head_on_multi_mode_c_01.png`, $d_{\min}=1.53\text{ m}$, `0%` intrusi Personal): ![head_on_multi_mode_c_01](phase5_plots/trial_head_on_multi_mode_c_01.png)
* **Crossing / Group (`mode_a` vs `mode_c`):**
  * Mode A (`trial_crossing_group_mode_a_01.png`, $d_{\min}=0.53\text{ m}$): ![crossing_group_mode_a_01](phase5_plots/trial_crossing_group_mode_a_01.png)
  * Mode C (`trial_crossing_group_mode_c_01.png`, $d_{\min}=1.79\text{ m}$): ![crossing_group_mode_c_01](phase5_plots/trial_crossing_group_mode_c_01.png)
* **Overtaking (`mode_b`):**
  * Mode B (`trial_overtake_mode_b_01.png`, $d_{\min}=1.26\text{ m}$, `0%` intrusi Personal): ![overtake_mode_b_01](phase5_plots/trial_overtake_mode_b_01.png)

---

## 6. Catatan Pengembangan Lanjutan (*Future Work*)

1. **Elips Personal/Safe Space Dinamis Penuh:**
   Saat ini `AsymmetricSocialLayer` sudah memanjangkan sigma depan mengikuti kecepatan manusia (`personal_sigma + velocity_scale * speed`). Pengembangan berikutnya dapat menjadikannya **elips dinamis penuh** yang menyesuaikan sumbu mayor maupun minor terhadap vektor kecepatan, arah hadap, dan *covariance* ketidakpastian Kalman Filter — membesar saat manusia bergerak cepat dan mengecil saat diam atau di koridor sempit.
2. **Aturan Menyalip Lalu Lintas Indonesia Murni:**
   Memindahkan penalti lateral ke sisi kiri relatif terhadap **manusia**, sehingga saat *head-on* robot otomatis belok **kiri** dan saat *overtaking* searah robot menyalip lewat **kanan**.
3. **Penghalusan Keluaran SFM (*Low-Pass Filter*):**
   Menambahkan *low-pass* / *exponential smoothing* pada koreksi kecepatan SFM untuk menurunkan `linear_jerk_rms` tanpa mengurangi responsivitas menghindar.
4. **Fusi Kamera–LiDAR & Sudut Pemasangan RealSense:**
   Meninggikan/menegakkan sudut bracket RealSense dan menggabungkan hasil deteksi kamera dengan *leg clustering* LiDAR 360° agar manusia tetap terdeteksi pada jarak `< 1.0 m` dan di luar FOV kamera.
5. **Skala Eksperimen & Porting ke ROS 2 Nav2:**
   Menambah jumlah repetisi (`n ≥ 5–10`) dengan jendela rekam lebih panjang (`≥ 60 s`) untuk uji signifikansi statistik, serta mem-port plugin `AsymmetricSocialLayer` ke **ROS 2 Nav2** agar bisa dibandingkan langsung dengan Nav2 native.
