# Plan: dynamic object filtering + TensorRT quantization

Status: **approved by Khansa on 2026-12-12**. Work branch: `jetson` (base commit `eb6c81e`).
Written in Phase A from reading the code; `Doc/DYNAMIC_FILTERING_PORTING.md` and the handover document
did not exist yet. When they arrive, check them against this plan (section 2).

## 0. Decisions taken at approval

Khansa approved the whole plan; open questions in section 9 that were not answered explicitly use the
default proposed in the plan:

| # | Question | Decision |
|---|---|---|
| 1 | Wait for porting doc / handover? | No, start now; reconcile when it arrives. |
| 2 | Dynamic classes | `DynamicFiltering.Classes: [0]` (person). Configurable in the YAML. |
| 3 | Feature exclusion | Option A (mask inside `ORBextractor`, before `DistributeOctTree`), `Region: 0` (bbox) default, `Dilation: 10` px. |
| 4 | Dynamic ellipsoid depth | Median depth of static map points in a band at the bottom of the bbox, fallback to the mean scene depth. Visualization/log only. |
| 5 | Log filenames | `dynamic_detections.csv` and `dynamic_frame_stats.csv` in the output folder (same pattern as `tracking_timer.csv`). |
| 6 | Quantization inputs | Validation set, calibration folder and input size (320/640) are CLI arguments of the scripts, not hard-coded; Khansa picks them on the Jetson. Availability of Python `tensorrt`/`pycuda` on the Jetson is checked by the script. |
| 7 | Branch | Work directly on `jetson`; one commit per feature, no Claude co-author trailer. |

The `frame` column in the logs is the index of the image in `rgb.txt` (0-based), same as
`frame_states_<out_name>.csv`; it is a counter that is never reset (not `Frame::mnId`).

## 1. Peta kondisi sekarang

**Detection masuk ke pipeline**
- `Examples/oa-slam.cc:357` manggil `detector->detect(im)` sebelum tracking, terus `SLAM.TrackMonocular(im, t, detections, false)` (`:365`), lanjut ke `System::TrackMonocular` → `Tracking::GrabImageMonocular` (`src/Tracking.cc:290`).
- Di `GrabImageMonocular`, `Frame` dibikin duluan (`:312-315`, ORB extraction). Detection baru dipakai setelahnya.
- `current_frame_good_detections_` = detection dengan score > `oa3::P().det_score` (0.5, env var `OA_DET_SCORE`, `include/oa3_params.h`).

**Backend YOLOv8n-seg**
- `.onnx` → `ObjectDetector::detect` (`src/ImageDetections.cc`), OpenCV DNN di CPU.
- `.engine` → `TRTDetector::detect` (`src/TRTDetector.cc`), TensorRT 8.5.
- Post-processing di dua backend sama: threshold score 0.5 di-hardcode, NMS 0.45, preprocessing `blobFromImage` (resize biasa tanpa letterbox, swap RB, /255).
- Mask segmentasi udah di-decode dan disimpan di `Detection::mask` (CV_8U seukuran gambar, `include/ImageDetections.h:56`), tapi sekarang gak dipakai di mana pun.

**Object track dan ellipsoid** (semua di `Tracking::GrabImageMonocular`, `:402-646`)
- **Asosiasi.** Hungarian (`dlib::max_cost_assignment`) dengan cost = max(IoU 2D ke bbox terakhir, IoU 3D ke proyeksi ellipsoid). Ada juga paksaan match kalau jumlah map point bersama dalam bbox > `nb_match`. Track yang gak ke-match jadi `ObjectTrack::CreateNewObjectTrack`.
- **Status track.** `ONLY_2D` → `INITIALIZED` → `IN_MAP`.
  - `ONLY_2D` → `INITIALIZED`: `ObjectTrack::ReconstructFromCenter` (`src/ObjectTrack.cc:163`) men-triangulasi pusat dari banyak view. Butuh beda sudut ≥ 10° dan > `min_obs` observasi.
  - Abis itu `OptimizeReconstruction` (`:270`).
  - `INITIALIZED` → `IN_MAP`: kalau observasi ≥ `map_obs` dan `CheckReprojectionIoU(0.3)` lolos, `InsertInMap` → `Map::AddMapObject`.
- **`LocalObjectMapping::Run`** (`src/LocalObjectMapping.cc:53-140`) ngoptimasi ellipsoid dan nge-merge objek yang overlap. Yang diubah cuma ellipsoid, pose kamera gak disentuh.

**Objek dipakai buat pose kamera di dua tempat**
- **Relokalisasi.** `Tracking::RelocalizationFromObjects` (`:1781`) jalan pakai P3P dari ellipsoid `mpMap->GetAllMapObjects()` dan bbox detection. Ini aktif di mode `points+objects` yang dipakai semua run.
- **Local BA.** `Optimizer::LocalBundleAdjustment` (`src/Optimizer.cc:474`, edge ellipsoid di `:690-775`), tapi cuma kalau `use_objects_in_local_BA` = 1/2. `oa-slam.cc:242` ngirim `false` (= 0), jadi sekarang mati.
- Loop closing (`LoopClosing.cc`) dan global BA gak pakai objek sama sekali.

## 2. Porting doc vs repo ini

Belum bisa, karena filenya gak ada. Begitu masuk, tiap file/fungsi yang disebut di situ kucek satu-satu, terus kubikin tabel "langsung pakai / perlu adaptasi / gak berlaku".

## 3. Desain pengecualian fitur

**Tempat filter: di level `Frame`, bukan di tiap jalur.** Semua jalur turunan ambil keypoint dari `Frame`, dan `KeyFrame` nyalin dari `Frame`. Kalau keypoint di area dinamis gak pernah ada di `Frame`, otomatis semua jalur ikut terkecualikan: inisialisasi (`MonocularInitialization`), `TrackReferenceKeyFrame`, `TrackWithMotionModel`, `TrackLocalMap`, `CreateNewKeyFrame`, triangulasi di `LocalMapping`, relokalisasi BoW/PnP, loop closing (BoW + Sim3), dan BA. Detection udah ada sebelum `Frame` dibikin (`oa-slam.cc:357`), jadi tinggal dikirim masuk. Yang perlu diubah:
- `Frame` monokular dapat parameter mask pengecualian opsional. Defaultnya kosong, jadi baseline sama sekali gak berubah.
- `Tracking::GrabImageMonocular` nyusun mask itu dari detection dinamis sebelum bikin `Frame`.

**Mask sebelum ekstraksi atau buang keypoint setelahnya?**
- **(A) Filter di dalam ORBextractor, sebelum `DistributeOctTree`** (`src/ORBextractor.cc:771`/`840`). Ini rekomendasiku.
  - Kuota `nFeatures` tetap kepakai penuh di area statis, karena quadtree nyebar ulang fitur ke area yang tersisa.
  - Mask disesuaiin per level piramida.
  - Parameter `_mask` di `operator()` sekarang diabaikan. Jalur yang sama bisa dipakai, dan file-nya di `src/`, bukan `Thirdparty/`.
- **(B) Buang keypoint setelah ekstraksi.** Lebih simpel, tapi jumlah fitur langsung turun sebanding luas area dinamis. Di `walking_*`, orang bisa nutup 30–50% gambar, dan itu ningkatin risiko tracking LOST.
- **Jangan hitamin piksel gambar.** Batas mask yang kehitamin malah jadi corner palsu.

**Bbox atau mask?** Default bbox sesuai spec, mask sebagai opsi (`DynamicFiltering.Region: 0/1`). Ada margin dilatasi yang bisa diatur (`DynamicFiltering.Dilation`), karena deskriptor ORB ngambil patch radius ~15 px. Keypoint yang mepet batas masih "ngelihat" orangnya.

Catatan: bbox orang di sekuens walking juga nutup banyak background statis. Jadi kemungkinan mask bakal lebih bagus, dan itu layak dibandingin nanti.

## 4. Desain ellipsoid dinamis

**Jalur terpisah total dari peta.** Track dinamis disimpan di struktur baru di `Tracking` (misalnya `DynamicObjectTracker`), gak pernah masuk `objectTracks_` atau `Map::map_objects_`. Akibatnya:
- Gak ikut `RelocalizationFromObjects`.
- Gak ikut LBA, termasuk kalau `use_objects_in_local_BA` dinyalain.
- Gak ikut merge di `LocalObjectMapping`.
- Gak kesimpen ke `map_objects_*.obj`.

Pengaruhnya ke pose kamera jadi nol, dan itu dijamin dari strukturnya, gak perlu banyak `if` di mana-mana.

**Asosiasi.** Pakai IoU 2D ke bbox terakhir dengan kategori yang sama (Hungarian, threshold `iou2d` yang sama). IoU 3D dan map point gak dipakai, karena objek dinamis gak punya map point.

**Estimasi per frame.** Spec nulis "detection + depth", tapi sistem ini monokular, jadi gak ada depth. Usulanku:
- Kedalaman diambil dari median kedalaman map point statis di pita tipis tepat di bawah atau sekitar bbox, kira-kira titik lantai tempat kaki orang.
- Kalau map point di situ gak cukup, fallback ke `current_mean_depth_` (udah dihitung di `:363-386`).
- Pusat ellipsoid = back-projection pusat bbox di kedalaman itu.
- Sumbu x/y = ukuran bbox × kedalaman / f. Sumbu z = rasio prior per kelas.
- Bentuk di-smoothing pakai EMA. Pose diperbarui tiap frame.
- Satuannya skala SLAM, bukan meter. Ini cuma buat visualisasi dan log, gak bisa diklaim akurat secara metrik.

**Kelas "dinamis" yang ternyata diam.** Karena berbasis kelas, objeknya tetap dianggap dinamis:
- Fiturnya tetap dibuang.
- Ellipsoid-nya tetap diperbarui tiap frame (kelihatannya diam di tempat).
- Gak pernah jadi landmark.
- Track dihapus kalau gak terlihat > `time_diff` frame.

**Tampilan di viewer.**
- Map viewer (`MapDrawer`): ellipsoid dinamis digambar dengan warna khusus (misalnya merah, wireframe lebih tipis), plus jejak pusat beberapa frame terakhir.
- `FrameDrawer`: bbox dinamis dikasih label "DYN", dan keypoint yang dibuang ditandain.
- AR viewer gak diubah.

## 5. Format log

File `dynamic_detections.csv` di `output_folder`, ditulis tiap frame lewat pola `FileManager` yang udah ada (kayak `tracking_timer.csv`). Satu baris per detection dinamis:

`frame, timestamp, track_id, category_id, score, x1, y1, x2, y2, region(bbox|mask), mask_area_px, center_x, center_y, center_z, axis_a, axis_b, axis_c, depth_source(floor|mean)`

Plus `dynamic_frame_stats.csv` per frame: `frame, n_dynamic_dets, n_kp_before, n_kp_after`. File ini juga yang dipakai buat ngecek "switch mati = baseline".

## 6. Rencana kuantisasi

**Yang bisa dikerjain di laptop:**
- Nulis semua script dan tool.
- Build dan cek tanpa TensorRT (guard `USE_TENSORRT`).
- Benchmark FP32 ONNX (OpenCV DNN dan ONNX Runtime) sebagai referensi.
- Nyiapin evaluasi mAP.

**Yang harus di Jetson:** build engine FP32/FP16/INT8, kalibrasi INT8, benchmark latency, mAP engine, dan run SLAM per precision.

**Kalibrasi INT8.** `trtexec` di TensorRT 8.5 cuma bisa baca calibration cache yang udah jadi, gak bisa bikin dari gambar. Jadi perlu script Python pakai TensorRT Python API + `IInt8EntropyCalibrator2`. Preprocessing-nya harus sama persis kayak `TRTDetector` (resize biasa, RGB, /255). Sumber gambarnya: lihat pertanyaan.

**Script yang ditambah:**
- `tools/trt/build_engine_int8.py`: kalibrasi dan build engine.
- `tools/bench_detector.cc` (executable baru): warmup 50, ukur 500, waktu preprocess/inference/postprocess dipisah. Dua backend bisa.
- `tools/trt/eval_map.py`: prediksi ke format COCO JSON, terus pycocotools buat box/mask mAP.
- Perintah dan log build ditaruh di `oa3-agent/engine_build/`.

**Pemilihan precision saat runtime.** Tetap lewat path engine (argumen ke-4, `det_json` di config oa3). Ganti precision gak perlu compile ulang. Ditambah satu baris `EFFECTIVE DETECTOR=<file> PRECISION=<...>` di stdout supaya kecatat di log.

## 7. Daftar file

| File | Status | Alasan |
|---|---|---|
| `include/Frame.h`, `src/Frame.cc` | M | constructor monokular nerima mask pengecualian opsional |
| `include/ORBextractor.h`, `src/ORBextractor.cc` | M | mask dipakai sebelum `DistributeOctTree` (opsi A) |
| `include/Tracking.h`, `src/Tracking.cc` | M | baca key YAML, pisahin detection statis/dinamis, susun mask, panggil tracker dinamis, log |
| `include/DynamicObjects.h`, `src/DynamicObjects.cc` | A | track dinamis: asosiasi, estimasi ellipsoid, log CSV |
| `include/MapDrawer.h`, `src/MapDrawer.cc` | M | gambar ellipsoid dinamis |
| `include/FrameDrawer.h`, `src/FrameDrawer.cc` | M | label DYN dan keypoint yang dibuang |
| `src/System.cc` | M | nyambungin tracker dinamis ke `MapDrawer` |
| `Examples/oa-slam.cc` | M | cetak baris `EFFECTIVE DETECTOR` |
| `CMakeLists.txt` | M | source baru dan executable `bench_detector` |
| `Cameras/TUM1/2/3.yaml`, `bonn.yaml` | M | blok `DynamicFiltering.*` dengan `Enable: 0` |
| `tools/bench_detector.cc`, `tools/trt/*.py` | A | Goal 2 |
| `Doc/PLAN_DYNAMIC_FILTERING.md`, `Doc/CHANGES_DYNAMIC_FILTERING.md` | A | plan yang di-approve dan log perubahan |

Gak ada file yang dihapus. `Thirdparty/` dan `Vocabulary/` gak disentuh.

**Key YAML baru.** Kalau key-nya gak ada, nilainya default ke 0, jadi YAML lama tetap jalan:
- `DynamicFiltering.Enable` (0/1)
- `.Classes` (list ID COCO)
- `.Region` (0 = bbox, 1 = mask)
- `.Dilation` (px)
- `.DrawEllipsoids`

## 8. Fase implementasi

Smoke test tiap fase: build di laptop, terus satu run `fr3_walking_xyz` yang dipotong (misalnya 300 frame pertama), viewer nyala.

0. **Persiapan.** Simpan plan ke `Doc/`, build baseline `jetson` di laptop, smoke run, simpan statistik keypoint per frame. Selesai kalau baseline bisa di-build dan jalan.
1. **Config, klasifikasi, dan log** (belum ada perubahan perilaku). Selesai kalau log dinamis keluar, dan dengan `Enable: 0` jumlah keypoint per frame sama persis kayak fase 0. Trajektori gak bisa dibandingin persis, karena ORB-SLAM multithread gak deterministik.
2. **Pengecualian fitur** (bbox, mask, dilatasi). Selesai kalau gak ada keypoint di dalam region dinamis (dicek otomatis dari log), tracking jalan, dan jumlah keypoint tetap dekat `nFeatures` (opsi A).
3. **Pemisahan track dinamis.** Selesai kalau `LANDMARK_NEW` gak pernah muncul untuk kelas dinamis dan `map_objects_*.obj` gak berisi kelas dinamis.
4. **Ellipsoid dinamis dan viewer.** Selesai kalau ellipsoid kelihatan ngikutin orang di viewer, dan isi log masuk akal.
5. **Tool kuantisasi.** Selesai kalau semuanya ke-compile di laptop, benchmark ONNX jalan, dan perintah buat Jetson udah tertulis.
6. **Review.** Subagent `diff-reviewer`, perbaikan, terus laporan pakai `change-report`. Detail run evaluasi sengaja belum masuk, sesuai permintaanmu.

## 9. Risiko dan pertanyaan

Risiko:
- **Threshold detector.** Threshold 0.5 di-hardcode di dua detector. Orang dengan confidence < 0.5 gak pernah sampai ke filter, jadi fiturnya tetap kepakai.
- **File ignore.** Kalau file `categories_to_ignore` berisi kelas dinamis, kelas itu hilang sebelum sempat difilter. Ini bakal kukasih warning saat start.
- **Build di laptop.** `bin/` belum ada, jadi aku belum tau branch `jetson` bisa di-build di laptop atau gak. Ini dicek di fase 0.

Pertanyaan:
1. Porting doc atau file handover: kapan masuk? Mau aku tunggu sebelum fase 1?
2. Kelas dinamis default cuma `[0]` (person), atau ditambah yang lain (misalnya hewan, kendaraan)?
3. Pengecualian fitur: setuju opsi A (filter di extractor) sebagai default? Dilatasi default berapa px? Usulanku 10.
4. Kedalaman ellipsoid dinamis dari map point lantai di bawah bbox (fallback mean depth): oke buat keperluan visualisasi?
5. Nama file log: oke pakai `dynamic_detections.csv`, atau mau ada sufiks `out_name` kayak `camera_poses_<name>_tum.txt`?
6. Kuantisasi:
   - Validation set buat mAP pakai apa? Misalnya subset COCO val2017 (perlu download ~1 GB).
   - Di Jetson ada Python `tensorrt` dan `pycuda`?
   - Kalibrasi dan input size: masih nunggu konfirmasimu.
7. Kerja langsung di `jetson`, atau bikin branch `feat/dynamic-filtering` dari `jetson`?
