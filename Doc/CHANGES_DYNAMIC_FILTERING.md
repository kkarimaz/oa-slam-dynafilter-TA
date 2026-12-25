# Laporan perubahan: dynamic object filtering + kuantisasi TensorRT

Plan yang di-approve: `Doc/PLAN_DYNAMIC_FILTERING.md`. Base: branch `jetson`, commit `eb6c81e`.
Perubahan kode ada di 14 commit, dari `e585e7b` sampai `cef18d3` (31 file termasuk dokumen ini, +2277/−18 baris sebelum laporan ini ditulis), plus commit laporan ini. Bagian 1–9 adalah laporan
akhir. Lampiran di bawahnya berisi log per fase, termasuk angka smoke test.

## 1. Ringkasan

- Dengan satu saklar YAML (`DynamicFiltering.Enable`), binary yang sama bisa jalan sebagai OA-SLAM asli atau dengan filtering objek dinamis.
- Detection dari kelas COCO yang dianggap dinamis (default: person) dipisahkan **sebelum** ekstraksi ORB. Region-nya (bbox atau mask segmentasi, plus dilatasi) dibuang dari ekstraksi, jadi fitur di objek dinamis tidak pernah ada di `Frame`/`KeyFrame`. Akibatnya fitur itu tidak dipakai di inisialisasi, tracking, keyframe, triangulasi, relokalisasi, loop closing, maupun BA.
- Budget fitur ORB tetap terpakai penuh di area statis (filter sebelum `DistributeOctTree`).
- Objek dinamis tidak pernah jadi object track / landmark ellipsoid, dan tidak dipakai relokalisasi berbasis objek. Objek statis tetap seperti OA-SLAM asli.
- Objek dinamis tetap dilacak (ID per track) dan diberi ellipsoid per frame untuk visualisasi (merah di map viewer) dan log. Ellipsoid ini tidak masuk optimisasi apa pun.
- Dua log CSV baru per run: `dynamic_frame_stats.csv` dan `dynamic_detections.csv`.
- Tool kuantisasi: benchmark detector standalone (C++), kalibrasi INT8, build engine FP32/FP16/INT8, evaluasi mAP box/mask, dan ringkasan + plot. Bagian TensorRT harus dijalankan di Jetson.

## 2. File yang diubah / ditambah / dihapus

Tidak ada file yang dihapus. `Thirdparty/` dan `Vocabulary/` tidak diubah (library DBoW2/g2o dan `ORBvoc.txt` hasil build yang gitignored disalin ke laptop untuk build lokal).

| Path | Status | Apa yang berubah | Kenapa |
|---|---|---|---|
| `include/DynamicObjects.h`, `src/DynamicObjects.cc` | A | settings `DynamicFiltering.*`, `BuildExclusionMask`, `DynamicObjectTracker`, `DynamicFrameLog` | semua logika baru di satu modul |
| `include/Tracking.h`, `src/Tracking.cc` | M | baca settings; `SplitDetections` sebelum `Frame`; mask ke `Frame`; `UpdateDynamicObjects`; `WriteDynamicLog`; reset tracker | titik masuk filtering |
| `include/ORBextractor.h`, `src/ORBextractor.cc` | M | parameter `mask` dipakai, filter per sel FAST, penghitung kandidat | pengecualian fitur (opsi A) |
| `include/Frame.h`, `src/Frame.cc` | M | constructor monokular terima `exclusionMask` opsional | meneruskan mask ke ekstraktor |
| `include/MapDrawer.h`, `src/MapDrawer.cc`, `src/Viewer.cc` | M | `DrawDynamicObjects` + pemanggilannya | ellipsoid dinamis di map viewer |
| `include/FrameDrawer.h`, `src/FrameDrawer.cc` | M | arsiran region dikecualikan, bbox `DYN <id>` | tampilan frame |
| `include/ImageDetections.h`, `src/ImageDetections.cc`, `src/TRTDetector.cc` | M | `DetectionTiming` per tahap | benchmark latency |
| `Examples/oa-slam.cc` | M | warning file ignore vs kelas dinamis; 3 baris `EFFECTIVE DETECTOR*` | keamanan konfigurasi, log run |
| `CMakeLists.txt` | M | `src/DynamicObjects.cc`, target `bench_detector` | build |
| `Cameras/TUM1.yaml`, `TUM2.yaml`, `TUM3.yaml`, `bonn.yaml` | M | blok `DynamicFiltering.*`, `Enable: 0` | saklar config |
| `tools/bench_detector.cc` | A | micro-benchmark + dump detection | Goal 2 |
| `tools/trt/calibrate_int8.py`, `build_engines.sh`, `eval_map.py`, `quant_summary.py`, `README.md` | A | kalibrasi, build engine, mAP, ringkasan, langkah Jetson | Goal 2 |
| `Doc/PLAN_DYNAMIC_FILTERING.md`, `Doc/CHANGES_DYNAMIC_FILTERING.md` | A | plan + laporan ini | dokumentasi |
| `.gitignore` | M | `archify/` | diagram lokal |

## 3. Perubahan per modul

**Tracking** (`src/Tracking.cc`)
- Constructor (`:191`): baca `DynamicFilteringSettings`, cetak, buat `DynamicFrameLog`. Kalau `Enable: 1`, buat `DynamicObjectTracker` dan daftarkan ke `MapDrawer`.
- `GrabImageMonocular`: dulu `Frame` dibuat dulu, lalu detection disaring score > 0,5. Sekarang `SplitDetections` (`:324`, definisi `:674`) dipanggil dulu. Ia menyaring score, memisahkan statis/dinamis, dan membangun mask. Setelah itu `Frame` dibuat dengan mask (`:328`). Tidak ada kode di antara kedua titik itu yang memakai detection, jadi urutan baru setara dengan baseline.
- `current_frame_good_detections_` sekarang hanya berisi detection statis saat filtering aktif (semua detection kalau mati). List ini satu-satunya input asosiasi objek dan `RelocalizationFromObjects`.
- `UpdateDynamicObjects` (`:705`) dipanggil tiap frame sebelum `FrameDrawer::Update`, di cabang tracking biasa (`:404`) dan relokalisasi paksa (`:353`).
- `WriteDynamicLog` (`:717`) dipanggil di akhir tiap frame. `Reset` (`:2173`) ikut mengosongkan tracker dinamis.

**ORBextractor** (`src/ORBextractor.cc`)
- Dulu `mask` diabaikan. Sekarang `operator()` menyimpan mask yang valid (`:1092`), dan `ComputeKeyPointsOctTree` memanggil `FilterByExclusionMask` (`:772`) setelah tiap pemanggilan FAST per sel (`:840`, `:848`).
- Filter jalan sebelum cek "sel kosong", jadi sel yang sebagian tertutup tetap mencoba `minThFAST`. Koordinat corner dipetakan ke gambar asli dengan × `mvScaleFactor[level]`.
- Mask kosong menghasilkan perilaku asli (diverifikasi bit per bit).

**Frame** (`src/Frame.cc:175`, `:192`): constructor monokular memanggil ekstraktor langsung dengan mask. Stereo/RGB-D tidak berubah.

**ObjectTrack / MapObject / LocalObjectMapping / Optimizer / LoopClosing / LocalMapping**: tidak diubah. Objek dinamis tidak pernah sampai ke modul-modul ini karena struktur input Tracking.

**DynamicObjectTracker** (`src/DynamicObjects.cc:137–291`)
- Hungarian 2D-IoU per kategori.
- Kedalaman dari map point statis di bawah bbox (`EstimateDepth`, `:137`), fallback ke rata-rata kedalaman scene.
- Ellipsoid dari ukuran bbox, smoothing EMA, jejak pusat.
- Track kedaluwarsa setelah `time_diff` frame. Akses viewer lewat salinan ber-mutex.

**Viewer**
- `MapDrawer::DrawDynamicObjects` (`src/MapDrawer.cc:430`, dipanggil dari `src/Viewer.cc:174` di menu "Show Objects"): ellipsoid wireframe merah tipis + jejak oranye, hanya untuk objek yang diestimasi di frame terakhir.
- `FrameDrawer` (`src/FrameDrawer.cc:241`, `:312`): region dikecualikan diarsir merah 30%, bbox dinamis merah berlabel `DYN <id>`.

**Detector wrapper**: `ObjectDetector::detect` (`src/ImageDetections.cc:276`) dan `TRTDetector::detect` (`src/TRTDetector.cc:248`) mencatat durasi preprocess / inference / postprocess. Output detection tidak berubah.

**oa-slam**
- Warning kalau kelas dinamis juga ada di file ignore (`Examples/oa-slam.cc:149`).
- `oa3::P()` dipanggil lalu 3 baris `EFFECTIVE DETECTOR`, `DETECTOR_BACKEND`, `DETECTOR_PRECISION` dicetak setelah 7 baris `OA_*` (`:293`).

## 4. Parameter config baru

| Key | Default (key tidak ada) | Nilai di `Cameras/*.yaml` | Efek |
|---|---|---|---|
| `DynamicFiltering.Enable` | 0 | 0 | 0 = OA-SLAM asli; 1 = filtering, objek dinamis keluar dari peta, tracker dinamis aktif |
| `DynamicFiltering.Classes` | `[0]` | `[0]` | ID kelas COCO (0–79, indeks model) yang dianggap dinamis |
| `DynamicFiltering.Region` | 0 | 0 | 0 = bbox, 1 = mask segmentasi (fallback bbox kalau mask kosong) |
| `DynamicFiltering.Dilation` | 10 | 10 | pelebaran region (px, gambar asli) |
| `DynamicFiltering.DrawEllipsoids` | 1 | 1 | gambar ellipsoid dinamis di map viewer |

Parameter yang sudah ada dan ikut dipakai tracker dinamis: `OA_IOU2D` (default 0,2) dan `OA_TIME_DIFF` (default 30).
Threshold score detection tetap `OA_DET_SCORE` (default 0,5).

## 5. Keputusan desain

- **Filter di level `Frame`, bukan di tiap jalur.** Semua jalur mengambil keypoint dari `Frame`/`KeyFrame`, jadi satu titik cukup. Alternatif yang ditolak: menambal tiap jalur (init, tracking, mapping, reloc, loop, BA), karena rawan ada yang terlewat.
- **Opsi A: buang corner FAST sebelum `DistributeOctTree`.** Alternatif yang ditolak: (B) buang keypoint setelah ekstraksi, karena jumlah fitur turun sebanding luas orang (di smoke test ±35% fitur jatuh di bbox orang). Juga ditolak: menghitamkan piksel, karena tepi hitam jadi corner palsu.
- **Filter sebelum cek sel kosong**, supaya sel yang sebagian tertutup tetap dapat fitur dari threshold rendah.
- **Bbox default, mask opsi.** Sesuai spec. Mask membuang area lebih kecil (smoke test: 79 rb vs 120 rb px per frame berorang).
- **Objek dinamis dipisah secara struktural** (tidak masuk `current_frame_good_detections_`). Ini menjamin nol pengaruh ke pose kamera lewat objek tanpa perlu `if` di Optimizer/LocalObjectMapping/relokalisasi.
- **Ellipsoid dinamis single-view per frame** (bukan inisialisasi multi-view OA-SLAM, yang mengasumsikan objek diam). Kedalaman dari "lantai di bawah kaki", fallback rata-rata scene, karena sistemnya monokular tanpa depth. Hanya untuk visualisasi dan log, satuannya skala SLAM.
- **Kelas dinamis berbasis label, tanpa cek gerakan.** Orang yang diam tetap dianggap dinamis (sesuai spec, cek gerakan di luar scope).
- **Precision dipilih lewat path engine** (argumen ke-4 / `det_json`), bukan key YAML: tidak perlu compile ulang, dan sudah cocok dengan harness oa3.
- **mAP dihitung dari detection C++** (dump `bench_detector`), supaya pipeline yang dievaluasi sama persis dengan yang dipakai SLAM.

## 6. Cara build & menjalankan

Build (laptop dan Jetson sama, TensorRT otomatis aktif kalau `nvinfer` ditemukan):
```bash
./build.sh            # pertama kali; setelah itu cukup: cd build && cmake .. && make -j4
```

Run monokular (dari folder output, `out_name` tanpa path):
```bash
R=/home/itmcs/khansa/oa-slam-yolov8n-seg
OASLAM_HEADLESS=1 $R/bin/oa-slam $R/Vocabulary/ORBvoc.txt <camera.yaml> <seq_dir>/rgb.txt <model> null points+objects <out_name>
```
- **Baseline**: `<camera.yaml>` = `Cameras/TUM3.yaml` (atau TUM1/TUM2/bonn sesuai sekuens), yang berisi `Enable: 0`.
- **Dynamic filtering**: salinan YAML yang sama dengan `DynamicFiltering.Enable: 1` (dan `Region: 1` untuk varian mask). Salinan ini belum dibuat, karena detail running sengaja ditunda.
- **Per precision**: `<model>` = `yolov8n-seg-640-fp32.engine` / `-fp16.engine` / `-int8.engine`. Precision tercatat di baris `EFFECTIVE DETECTOR_PRECISION`.
- **Harness oa3**: `cd oa3-agent && python3 -m oa3.<module> --config <config>.yaml`. Untuk filtering dan per-precision perlu config campaign baru (field `yaml:` dan `det_json:` per sekuens). Ini juga bagian dari detail running yang ditunda.

Tool kuantisasi: lihat `tools/trt/README.md` (kalibrasi → `build_engines.sh` → `bench_detector` → `eval_map.py` → `quant_summary.py`).

## 7. Hasil uji

Semua uji di laptop, pada subset lokal `walking_xyz` (172 gambar, tiap frame ke-5, tanpa ground truth). **ATE/RPE belum diukur sama sekali.** Angka di bawah hanya smoke test, bukan hasil skripsi.

- Build laptop (tanpa TensorRT) bersih di setiap commit.
- **Switch mati = baseline**: ekstraktor baru dengan mask kosong identik bit per bit dengan baseline (172 gambar, budget 3000 dan 6000), diuji dengan `OPENCV_FOR_THREADS_NUM=1` + `setarch -R`. Tanpa itu, baseline sendiri tidak deterministik.
- **Pengecualian fitur**: `n_keypoints_in_dynamic` maksimum 0 di mode bbox dan mask. Keypoint per frame berorang tetap 3163 (bbox) / 2974 (mask) dengan budget 3000. Overhead filter ±0,3 ms/frame.
- **Peta objek**: dengan `Enable: 0` dibuat 7 track orang, dengan bbox/mask 0. Track objek statis tetap dibuat.
- **Ellipsoid dinamis**: semua detection dinamis dapat `track_id`. Saat tracking OK selalu ada estimasi. `depth_source` selalu `mean`, tidak pernah `floor` (lihat bagian 8).
- **Viewer**: run dengan viewer menyala selesai tanpa crash. **Tampilan belum dicek secara visual.**
- **Stabilitas**: variasi state antar run besar di baseline maupun versi baru (frame OK 108–154 dari 172). Tidak ada indikasi regresi, tapi subset ini terlalu kecil untuk menilai akurasi.
- **Tool**:
  - `bench_detector` ONNX 320 di CPU laptop: end-to-end 26 ms.
  - `eval_map.py` dengan GT sintetis: mAP 1,0 (plumbing benar).
  - Preprocessing `calibrate_int8.py` identik dengan `blobFromImage`.
  - Guard kalibrasi diuji.
- **Belum diuji** (butuh Jetson): semua kode TensorRT (`TRTDetector` timing, `bench_detector` mode `.engine`, `calibrate_int8.py` bagian TensorRT/pycuda, `build_engines.sh`).
- **Review** `diff-reviewer`: tidak ada masalah blocking. 2 bug dan 2 celah diperbaiki (lihat lampiran fase 6).

## 8. Keterbatasan & risiko

- **Kedalaman ellipsoid dinamis kasar.** Di `walking_xyz` kaki orang hampir selalu terpotong tepi bawah gambar atau tertutup meja, jadi kedalaman = rata-rata scene. Posisi ellipsoid di sepanjang arah pandang tidak akurat. Ini hanya visualisasi, tidak boleh diklaim metrik.
- **Detektor jadi batas atas.** Miss detection (score < 0,5, orang terpotong, blur) berarti fitur orang lolos. Kelas di luar COCO tidak bisa difilter. INT8 bisa menurunkan recall, dan efeknya ikut ke ATE.
- **Kelas ≠ gerakan.** Orang yang diam (`sitting_*`) tetap dibuang, sehingga fitur statis ikut hilang. Benda statis yang digeser tidak difilter.
- **Dilatasi tetap 10 px di semua level piramida.** Patch deskriptor di level atas jauh lebih besar, jadi keypoint level atas dekat tepi region masih bisa "melihat" sebagian orang.
- **Baseline ORB-SLAM tidak deterministik** (OpenCV multithread + alamat memori). Perbandingan harus pakai pengulangan (5×) dan uji statistik, sesuai harness oa3.
- **Precision dari nama file engine.** Engine tanpa token `fp32/fp16/int8` tercatat `unknown`, misalnya engine lama `yolov8n-seg.engine`.
- **mAP dengan threshold 0,5** lebih rendah dari angka ultralytics. Hanya untuk membandingkan antar precision.
- **`gpu_mem_MB` di Jetson** adalah memori sistem bersama (`cudaMemGetInfo`), bisa terganggu proses lain.
- **Penyimpangan dari plan:**
  - `System.cc` tidak diubah, `Viewer.cc` diubah (1 panggilan).
  - `FrameDrawer` mengarsir region, bukan menandai keypoint yang dibuang, karena keypoint itu memang tidak pernah dibuat.
  - Rencana `tools/trt/build_engine_int8.py` jadi `calibrate_int8.py` + `build_engines.sh`.
  - Tambahan di luar daftar file plan: `quant_summary.py`, `tools/trt/README.md`, timing di `ImageDetections.h/.cc` + `TRTDetector.cc`, dan `.gitignore`.
- **Porting doc dan handover belum ada.** Desain ini belum dicocokkan dengan implementasi sebelumnya di repo lain.

## 9. TODO / yang perlu Khansa lakukan

1. **Cek viewer secara visual** di laptop. Contoh: jalankan `bin/oa-slam` tanpa `OASLAM_HEADLESS` dengan YAML `Enable: 1`, lalu lihat arsiran merah, label `DYN`, dan ellipsoid merah.
2. **Di Jetson:** `git pull`, build (`cd build && cmake .. && make -j4`). Ini juga pertama kalinya kode TensorRT di-compile. Kalau ada error, kirim log-nya.
3. **Putuskan:** ukuran input perbandingan (320/640), folder gambar kalibrasi (tidak boleh overlap dengan sekuens evaluasi), dan validation set mAP.
4. **Cek Python di Jetson:** `tensorrt`, `pycuda` atau `cuda-python`, `pycocotools`, `cv2` (`tools/trt/README.md` §0).
5. **Jalankan alur kuantisasi** di `tools/trt/README.md` (kalibrasi, build 3 engine, benchmark dengan `tegrastats`, mAP).
6. **Detail running** (masih ditunda): YAML `Enable: 1` (bbox dan mask) per kamera, config campaign oa3 untuk baseline vs filtering dan per precision, lalu run 5× dan evaluasi dengan protokol `-a`.
7. **Kalau porting doc / handover masuk ke `Doc/`:** cocokkan dengan implementasi ini.
8. **`CLAUDE.md` dan `.claude/` masih untracked:** putuskan mau di-commit atau tidak.

---

# Lampiran: log per fase

### Fase 0: persiapan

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

### Fase 1: config, klasifikasi statis/dinamis, log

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

### Fase 2: pengecualian fitur (opsi A)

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

### Fase 3: detection dinamis tidak masuk peta objek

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

### Fase 4: ellipsoid dinamis dan viewer

| File | Status | Isi |
|---|---|---|
| `include/DynamicObjects.h`, `src/DynamicObjects.cc` | M | `DynamicTrack` dan `DynamicObjectTracker` |
| `include/Tracking.h`, `src/Tracking.cc` | M | tracker dibuat kalau `Enable: 1`; `Update` dipanggil setelah `Track()`; record (track id + ellipsoid) masuk ke `dynamic_detections.csv`; ikut di-reset di `Tracking::Reset` |
| `include/MapDrawer.h`, `src/MapDrawer.cc` | M | `DrawDynamicObjects`: ellipsoid wireframe merah tipis + jejak pusat (oranye), hanya untuk objek yang terlihat di frame ini |
| `src/Viewer.cc` | M | panggil `DrawDynamicObjects` di samping `DrawMapObjects` (menu "Show Objects") |
| `include/FrameDrawer.h`, `src/FrameDrawer.cc` | M | region yang dikecualikan diarsir merah transparan, bbox dinamis merah berlabel `DYN <track id>` |

Penyimpangan kecil dari daftar file di plan: `System.cc` **tidak** diubah, karena `Tracking` sudah memegang
`MapDrawer` dan langsung memanggil `SetDynamicObjectTracker`. Sebagai gantinya `Viewer.cc` perlu satu panggilan tambahan.

Cara kerja `DynamicObjectTracker::Update` (per frame, hanya kalau ada detection dinamis):
1. Track yang tidak terlihat lebih dari `time_diff` frame (`OA_TIME_DIFF`, default 30) dihapus.
2. Asosiasi Hungarian (`dlib::max_cost_assignment`) dengan IoU 2D ke bbox terakhir, kategori sama, threshold
   `iou2d` (`OA_IOU2D`, default 0.2). Detection tanpa pasangan jadi track baru.
3. Kalau tracking OK: kedalaman z = median kedalaman map point (statis) di pita di bawah bbox (mulai setelah
   dilatasi, tinggi max(40 px, 0.3 × tinggi bbox)), minimal 5 titik → `depth_source=floor`. Kalau tidak cukup,
   pakai `current_mean_depth_` → `mean`. Kalau tracking tidak OK → tidak ada estimasi (`none`, kolom `nan`).
4. Pusat = back-projection pusat bbox di kedalaman z, ke world. Sumbu: a = ½ lebar × z/fx, b = ½ tinggi × z/fy,
   c = a × rasio prior (orang 0.5, lainnya 1.0). Orientasi mengikuti kamera saat ini. Pusat dan sumbu di-EMA (α = 0.5).
   Jejak 30 pusat terakhir disimpan untuk viewer.

Tracker tidak pernah menulis ke `Map`, `KeyFrame`, atau `MapPoint` (hanya membaca map point frame saat ini),
dan akses dari thread viewer lewat salinan ber-mutex (`GetTracks`).

Smoke test (subset `walking_xyz`):
- Semua detection dinamis dapat `track_id`; di frame dengan tracking OK selalu ada estimasi ellipsoid.
- **`depth_source=floor` tidak pernah terjadi**: tepi bawah bbox orang hampir selalu di tepi bawah gambar
  (172 dari 200 detection punya y2 ≥ 470), dan sisanya berada di belakang meja tanpa map point lantai.
  Jadi di sekuens ini kedalaman ellipsoid praktis selalu = rata-rata kedalaman scene. Posisinya di sepanjang
  arah pandang kasar, dan hanya layak untuk visualisasi.
- Run dengan viewer menyala selesai 172 frame tanpa crash. **Tampilan belum dicek secara visual.**
- Variasi state antar run tetap besar (OK 108–152 frame dari 172, baseline 111–154), tidak ada indikasi regresi.

### Fase 5: tool kuantisasi TensorRT

| File | Status | Isi |
|---|---|---|
| `include/ImageDetections.h`, `src/ImageDetections.cc`, `src/TRTDetector.cc` | M | `DetectionTiming` + `GetLastTiming()`: durasi preprocess / inference / postprocess (termasuk decode mask) dari `detect()` terakhir. Untuk TensorRT, inference termasuk copy host↔device. Output detection tidak berubah. |
| `Examples/oa-slam.cc` | M | echo detector yang dipakai (`EFFECTIVE DETECTOR=...`; versi akhir dipecah jadi 3 key, lihat fase 6). Precision engine diambil dari token `fp32/fp16/int8` di nama file. |
| `tools/bench_detector.cc`, `CMakeLists.txt` | A/M | executable `bin/bench_detector`: warmup 50 + ukur 500 iterasi, mean/p50/p95 per tahap, FPS, ukuran model, memori device (`cudaMemGetInfo`) dan peak RSS → 1 baris CSV. Mode `--dump` menulis detection (bbox, kelas, poligon mask) sebagai JSON lines untuk mAP. |
| `tools/trt/calibrate_int8.py` | A | kalibrasi INT8 dengan TensorRT Python API (`IInt8EntropyCalibrator2`), preprocessing identik dengan `TRTDetector`; menolak gambar kalibrasi yang ada di `seq_dir` config oa3 (`--forbid-config`); mencatat daftar gambar yang dipakai; opsional langsung menyimpan engine INT8 |
| `tools/trt/build_engines.sh` | A | `trtexec` FP32 / FP16 / INT8 (`--int8 --fp16 --calib=<cache>`) dari satu ONNX, log + `BUILD_COMMANDS.md` di `oa3-agent/engine_build/` |
| `tools/trt/eval_map.py` | A | daftar gambar dari anotasi COCO, lalu box mAP50, box mAP50-95, mask mAP50-95 (pycocotools) dari hasil `--dump` |
| `tools/trt/quant_summary.py` | A | gabungan CSV benchmark + JSON mAP + ATE per precision → `quant_summary.csv`, `latency_vs_map.png`, `ate_per_precision.png` |
| `tools/trt/README.md` | A | urutan langkah di Jetson |

Pemilihan precision saat runtime tetap lewat path engine (argumen ke-4 `oa-slam`, `det_json` di config oa3),
sesuai plan. Tidak ada key YAML `Detector.*`.

Diuji di laptop:
- `bench_detector` dengan ONNX 320 (CPU, OpenCV DNN), 100 gambar, warmup 10, 60 iterasi: preprocess 1,5 ms,
  inference 23,1 ms, postprocess 1,5 ms, end-to-end 26,2 ms (38 FPS). Ini cuma cek fungsi, bukan angka untuk skripsi.
- `--dump` + `eval_map.py` dengan ground truth sintetis dibuat dari dump itu sendiri → box dan mask mAP = 1,0
  (mapping kelas COCO-80→91, bbox, dan poligon mask benar). pycocotools dipasang di virtualenv scratchpad, bukan di sistem.
- Preprocessing `calibrate_int8.py` identik dengan `cv2.dnn.blobFromImage` (selisih maks 0,0 pada 320 dan 640).
- `quant_summary.py` dengan input dummy.

**Belum diuji** (tidak ada CUDA/TensorRT di laptop): kode TensorRT di `TRTDetector.cc` (timing) dan
`bench_detector` mode `.engine`, `calibrate_int8.py` bagian TensorRT/pycuda, `build_engines.sh`.
Semua harus dicek pertama kali di Jetson.

### Fase 6: review dan perbaikan

Subagent `diff-reviewer` membaca seluruh perubahan terhadap plan. Tidak ada masalah blocking. Yang diperbaiki:

| Temuan | Perbaikan | Commit |
|---|---|---|
| Ellipsoid dinamis tetap tergambar setelah orangnya pergi atau tracking LOST, karena tracker hanya di-update di frame berisi detection dinamis; track lama juga tidak pernah kedaluwarsa | `UpdateDynamicObjects` dipanggil tiap frame di kedua cabang, sebelum `FrameDrawer::Update`; viewer hanya menggambar track dengan `last_estimate_frame` = frame terakhir; daftar track dan indeks frame dibaca dalam satu lock | `60804fc` |
| Baris `EFFECTIVE DETECTOR=... BACKEND=... PRECISION=...`: harness oa3 hanya menyimpan `DETECTOR`; baris itu juga muncul sebelum 7 baris `OA_*` (`grep -m 7 EFFECTIVE` jadi tidak lengkap) | 3 key terpisah (`DETECTOR`, `DETECTOR_BACKEND`, `DETECTOR_PRECISION`), dicetak setelah `oa3::P()` mencetak baris `OA_*` | `f1996ca` |
| Cek overlap kalibrasi bisa terlewat diam-diam (`--forbid-config` opsional; config tanpa `seq_dir`) | `--forbid-config` wajib, gagal kalau tidak ada `seq_dir`, kutipan dibersihkan | `cef18d3` |
| Cache kalibrasi lama dipakai ulang tanpa cek ONNX/ukuran input | `<cache>.meta.json` (sha256 ONNX, input, daftar gambar); cache dipakai ulang hanya kalau cocok | `cef18d3` |
| Penyimpangan dari plan belum tercatat | dicatat di bagian 8 | (dokumen ini) |

Diverifikasi setelah perbaikan: build bersih, smoke run bbox (semua detection dinamis punya `track_id`), urutan
dan parse baris `EFFECTIVE` dengan regex harness, guard kalibrasi (12 folder sekuens terbaca, cache beda input ditolak).

### Fase 7: pencocokan dengan porting doc, persiapan campaign (2026-12-23, Jetson)

Dicocokkan dengan `Doc/DYNAMIC_FILTER_PORTING.md`. Inti desainnya sama; perbedaan yang ditutup di fase ini: saklar
ON/OFF tanpa mengubah YAML (porting doc 3.6) dan opsi tidak memfilter selama inisialisasi (porting doc 6.1).
Cek gerak (motion check) sengaja ditunda.

| File | Status | Isi |
|---|---|---|
| `include/DynamicObjects.h`, `src/DynamicObjects.cc` | M | key `DynamicFiltering.SkipDuringInit` (default 0); env var `OASLAM_DYNAMIC_FILTER`, `OASLAM_DYNAMIC_REGION`, `OASLAM_DYNAMIC_SKIP_INIT` (0/1) menimpa YAML; `PrintEffective` |
| `src/Tracking.cc` | M | `SplitDetections`: mask tidak dibuat selama belum inisialisasi kalau `SkipDuringInit: 1`. Objek dinamis tetap tidak jadi landmark |
| `Examples/oa-slam.cc` | M | cetak baris `EFFECTIVE OASLAM_DYNAMIC_*` untuk harness oa3 |
| `Cameras/TUM1.yaml`, `TUM2.yaml`, `TUM3.yaml`, `bonn.yaml` | M | `DynamicFiltering.SkipDuringInit: 0` |

Tanpa env var dan tanpa key baru, perilakunya sama dengan sebelumnya.

Di luar git (`oa3-agent/` dan model di-ignore):
- `oa3/common.py`, `oa3/runner.py`: `det_json` per cell dan perbaikan `--dry-run`, dari `dynamic-filter-oaslam`.
- `oa3/preflight.py`: cek `det_json` per cell.
- Path repo di `oa3_repeat5_gpu_fp16.yaml` dan `oa3_config_fp16.yaml` sekarang menunjuk ke repo ini.
- Config baru `oa3_region_check.yaml` (bbox vs mask, 45 run) dan `oa3_precision_filter.yaml` (300 run, belum dijalankan).
- `yolov8n-seg-640.onnx` serta engine FP32, FP16, dan INT8 (kalibrasi entropy, 492 frame) disalin dari `dynamic-filter-oaslam`.

Cek fungsi: 40 frame `walking_xyz` untuk FP32, FP16, INT8 (TensorRT) dan ONNX (CPU) selesai; keypoint di region dinamis 0.

Dokumen baru: `Doc/RINGKASAN_BIMBINGAN_DYNAMIC_FILTERING.md` (A, 2026-12-24), ringkasan uji bbox / mask / `SkipDuringInit`
(60 run) dan uji cek gerak (45 run). Tidak ada perubahan kode.

### Fase 8: metrik komputasi dan config campaign (2026-12-24, Jetson)

Semua file di bawah ada di `oa3-agent/` (di-ignore git, jadi tidak ikut ter-commit).

- **Ditambah `oa3/jtop_log.py`**: mencatat CPU, GPU, RAM, suhu, dan daya tiap 1 detik lewat service jtop, tanpa sudo. Dinyalakan dan dimatikan otomatis oleh runner kalau `execution.resource_logger: jtop`.
- **Ditambah `oa3/summary.py`**: tabel akurasi, waktu/FPS, dan resource/daya per sekuens dan mode (`oa3_summary.csv`, `OA3_summary.md`).
- **Diubah `oa3/evaluate.py`**: kolom baru untuk waktu (initial, SD, P95, total), FPS (mean, min, max), persentase frame yang selesai dalam satu periode kamera, waktu deteksi, energi per frame, ATE min, RPE SD/min, dan RPE rotasi (sebelumnya kosong kalau memakai evo). Nilai kolom lama lainnya tidak berubah (dicek ulang di 10 run uji margin).
- **Diubah `oa3/tegra.py`**: rata-rata RAM, RAM sebelum run, dan total daya dalam watt.
- **Diubah `oa3/runner.py`, `oa3/preflight.py`**: jumlah run bisa diatur per sekuens (`datasets.<seq>.runs`), dan waktu mulai/selesai pemrosesan frame dicatat supaya daya dan beban tidak ikut menghitung loading dan penyimpanan peta.
- **Diubah `oa3_precision_filter.yaml`**: mask + `SkipDuringInit`, 5 run untuk TUM dan 10 run untuk Bonn, total 375 run. Dijalankan 24-25 Desember 2026 lewat `run_precision_filter.sh`, semuanya selesai. Hasilnya ada di `Doc/RINGKASAN_BIMBINGAN_DYNAMIC_FILTERING.md` bagian 5.2.

Batasan: daya adalah jumlah rail modul dari jtop, bukan daya dari sumber listrik/baterai. CPU, GPU, RAM, dan daya diukur untuk seluruh mesin, bukan proses `oa-slam` saja.
