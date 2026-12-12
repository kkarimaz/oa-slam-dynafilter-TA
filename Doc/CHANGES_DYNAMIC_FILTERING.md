# Log perubahan: dynamic object filtering + kuantisasi TensorRT

Plan yang di-approve: `Doc/PLAN_DYNAMIC_FILTERING.md`. Base: branch `jetson`, commit `eb6c81e`.
Log ini di-update tiap fase. Laporan lengkap (format `change-report`) ditulis di akhir.

## Fase 0: persiapan

| File | Status | Isi |
|---|---|---|
| `Doc/PLAN_DYNAMIC_FILTERING.md` | A | plan Phase A yang di-approve, plus keputusan untuk pertanyaan terbuka |
| `Doc/CHANGES_DYNAMIC_FILTERING.md` | A | log ini |
| `.gitignore` | M | folder `archify/` (diagram lokal) di-ignore |

Build baseline di laptop: library DBoW2/g2o dan `ORBvoc.txt` diambil dari repo `oa-slam-yolov8n-seg` (source `Thirdparty/` identik, semuanya gitignored), lalu `cmake` + `make` di `build/`. Hasilnya `bin/oa-slam` jalan.

Smoke test: drive KINGSTON tidak ter-mount, jadi dipakai salinan lokal `walking_xyz`
(`~/Documents/coding/final_project_computer_vision/Dataset/rgbd_dataset_freiburg3_walking_xyz-rgb`,
172 gambar, tiap frame ke-5, tanpa ground truth). `rgb.txt` dibuat di scratchpad. Model: ONNX 320×320.
Baseline jalan sampai selesai. Variasi antar run besar: dari 3 run binary yang sama, jumlah frame
belum inisialisasi 6, 52, dan 10. Jadi state/trajektori antar run tidak bisa dibandingkan persis.

## Fase 1: config, klasifikasi statis/dinamis, log

| File | Status | Isi |
|---|---|---|
| `include/DynamicObjects.h`, `src/DynamicObjects.cc` | A | `DynamicFilteringSettings` (baca key `DynamicFiltering.*`), `BuildExclusionMask`, `DynamicFrameLog` |
| `include/Tracking.h`, `src/Tracking.cc` | M | baca settings di constructor; `SplitDetections` dipanggil **sebelum** `Frame` dibuat (dulu penyaringan score dilakukan setelahnya, tidak ada yang memakai detection di antaranya); `WriteDynamicLog` di akhir `GrabImageMonocular` |
| `Examples/oa-slam.cc` | M | warning saat start kalau kelas di file ignore juga ada di `DynamicFiltering.Classes` |
| `CMakeLists.txt` | M | `src/DynamicObjects.cc` |
| `Cameras/TUM1.yaml`, `TUM2.yaml`, `TUM3.yaml`, `bonn.yaml` | M | blok `DynamicFiltering.*` dengan `Enable: 0` |

Perilaku di fase ini: belum ada yang berubah. Detection dinamis cuma diklasifikasi, mask dibangun,
dan dicatat. Keypoint dan asosiasi objek masih sama seperti baseline.

Key YAML (kalau key tidak ada, nilai default dipakai):

| Key | Default | Efek |
|---|---|---|
| `DynamicFiltering.Enable` | 0 | 0 = OA-SLAM asli, 1 = filtering aktif |
| `DynamicFiltering.Classes` | `[0]` | ID kelas COCO yang dianggap dinamis |
| `DynamicFiltering.Region` | 0 | 0 = bbox, 1 = mask segmentasi (fallback ke bbox kalau mask kosong) |
| `DynamicFiltering.Dilation` | 10 | pelebaran region, px |
| `DynamicFiltering.DrawEllipsoids` | 1 | gambar ellipsoid dinamis di map viewer |

Log di folder output (`out_name/`):
- `dynamic_frame_stats.csv`, selalu ditulis (juga saat `Enable: 0`), satu baris per gambar:
  `frame,timestamp,state,n_detections,n_dynamic,excluded_area_px,n_fast_candidates,n_fast_masked,n_keypoints,n_keypoints_in_dynamic,filter_ms`
  - `frame` = indeks gambar di `rgb.txt` (mulai 0), sama dengan `frame_states_<out_name>.csv`.
  - `state` = state tracking setelah frame diproses (1 = belum inisialisasi, 2 = OK, 3 = LOST).
  - `excluded_area_px` = luas region yang dikecualikan setelah dilatasi (gabungan semua objek).
  - `n_keypoints_in_dynamic` = keypoint final yang jatuh di region itu (harus 0 setelah fase 2).
  - `n_fast_candidates`, `n_fast_masked` diisi di fase 2.
- `dynamic_detections.csv`, satu baris per detection dinamis:
  `frame,timestamp,track_id,category_id,score,x1,y1,x2,y2,region,mask_area_px,center_x,center_y,center_z,axis_a,axis_b,axis_c,depth_source`
  - `mask_area_px` = luas region objek itu **sebelum** dilatasi (piksel mask, atau luas bbox).
  - `track_id` dan kolom ellipsoid diisi di fase 4 (sebelumnya `-1`/`nan`).

Smoke test (`Enable: 1`, bbox): 137 dari 172 frame punya orang. Rata-rata region 95.655 px (31% gambar),
dan 1109 dari 3160 keypoint per frame (35%) jatuh di region dinamis. `Enable: 0`: `n_dynamic` selalu 0.

## Fase 2: pengecualian fitur (opsi A)

| File | Status | Isi |
|---|---|---|
| `include/ORBextractor.h`, `src/ORBextractor.cc` | M | parameter `mask` di `operator()` sekarang dipakai: corner FAST yang jatuh di piksel mask (non-zero) dibuang per sel grid **sebelum** `DistributeOctTree`. Lookup ke mask level 0 lewat koordinat × `mvScaleFactor[level]`. Mask kosong = perilaku asli. Tambahan penghitung `GetLastNumCandidates/GetLastNumMasked`. |
| `include/Frame.h`, `src/Frame.cc` | M | constructor monokular dapat parameter opsional `exclusionMask` (default kosong) yang diteruskan ke ekstraktor |
| `include/Tracking.h`, `src/Tracking.cc` | M | mask dari `SplitDetections` diberikan ke `Frame`; jumlah corner FAST dicatat di log |

Detail: mask diterapkan sebelum cek "sel kosong", jadi sel yang sebagian tertutup objek dinamis tetap
mencoba threshold FAST yang lebih rendah (`minThFAST`) di sisa areanya. Karena semua jalur (inisialisasi,
tracking, keyframe baru, triangulasi local mapping, relokalisasi, loop closing, BA) mengambil keypoint dari
`Frame`/`KeyFrame`, tidak ada jalur lain yang perlu diubah.

Dilatasi berlaku dalam piksel gambar asli, sama untuk semua level piramida. Di level tinggi, patch deskriptor
lebih besar (31 px × 1.2^level), jadi keypoint level atas yang dekat tepi region masih bisa "melihat" sebagian objek.

**Validasi switch mati = baseline.** Ditemukan bahwa ekstraktor ORB baseline sendiri **tidak deterministik**:
binary yang sama di gambar yang sama bisa menghasilkan keypoint berbeda (OpenCV multithread + alamat memori).
Dengan `OPENCV_FOR_THREADS_NUM=1` dan ASLR dimatikan (`setarch -R`), baseline jadi deterministik, dan
ekstraktor baru dengan mask kosong menghasilkan keypoint + deskriptor **identik bit per bit** dengan baseline
(172 gambar, budget 3000 dan 6000 fitur). Ini juga alasan run SLAM harus diulang (5×) untuk perbandingan.

Smoke test (172 gambar subset `walking_xyz`, 137 frame berisi orang):

| Mode | Keypoint/frame (frame berorang) | Keypoint di region dinamis (maks) | Region (px) | Corner FAST dibuang | `filter_ms` |
|---|---|---|---|---|---|
| bbox | 3163 | 0 | 120.092 | 7080 dari 11.243 | 0,30 |
| mask | 2974 | 0 | 79.008 | 4725 dari 9650 | 0,27 |

## Fase 3: detection dinamis tidak masuk peta objek

| File | Status | Isi |
|---|---|---|
| `src/Tracking.cc` | M | `SplitDetections`: kalau filtering aktif, detection dinamis **tidak** dimasukkan ke `current_frame_good_detections_` |
| `include/Tracking.h` | M | komentar arti `GetCurrentFrameGoodDetections` |

`current_frame_good_detections_` adalah satu-satunya input untuk asosiasi objek (`ObjectTrack::CreateNewObjectTrack`,
`AddDetection`) dan untuk `RelocalizationFromObjects`. Jadi objek dinamis tidak pernah jadi object track,
tidak pernah jadi `MapObject` (tidak ikut LBA objek, merge di `LocalObjectMapping`, atau `map_objects_*.obj`),
dan tidak dipakai relokalisasi berbasis objek. `n_detections` di log tetap menghitung semua detection (statis + dinamis).

Cek (print kategori sementara di pembuatan track, tidak di-commit), subset `walking_xyz`:

| Mode | Track baru per kategori |
|---|---|
| `Enable: 0` | person (0): 7, chair (56): 5, dining table (60): 1, tv (62): 5, mouse (64): 2, keyboard (66): 1 |
| bbox | person: 0, chair: 7, dining table: 1, tv: 6, mouse: 2, keyboard: 1 |
| mask | person: 0, chair: 6, dining table: 1, tv: 5, mouse: 2, keyboard: 1 |

Catatan: di subset ini baseline pun tidak pernah membuat landmark orang (`LANDMARK_NEW` kategori 0 = 0 di semua run),
karena rekonstruksi ellipsoid orang yang bergerak gagal. Jadi efek fase 3 baru terlihat di sekuens di mana
orangnya cukup diam untuk direkonstruksi (misalnya `sitting_*`).
