# Panduan Porting: Dynamic Feature Filtering ke SLAM Lain

> **Buat agent yang baca ini:** dokumen ini dibikin supaya bisa berdiri sendiri. Isinya
> ngejelasin persis apa yang diubah/ditambah waktu dynamic filtering diimplementasi di
> `oa-slam-new-dynafilter` (OA-SLAM, turunan ORB-SLAM2, mode monocular), plus kenapa, gimana
> ngebuktiinnya, dan pelajaran dari hasil benchmark-nya. Nama file/fungsi di repo target bisa
> beda: **cari padanannya dulu (lihat bagian 2), jangan copy-paste buta.**

---

## 0. Ringkasan satu paragraf

Tiap frame, deteksi objek (YOLOv8-seg) dicek. Deteksi yang kelasnya ada di daftar "dinamis"
(default: COCO `0` = person) dan score-nya ≥ threshold digabung jadi **satu mask biner**
(`CV_8UC1`, 255 = area dinamis), bisa dari bbox penuh atau dari mask segmentasi. Mask ini
dioper ke constructor `Frame`. Di sana, **tepat setelah ORB extraction dan sebelum apa pun
memakai keypoint**, semua keypoint (dan baris descriptor-nya) yang jatuh di pixel mask ≠ 0
dibuang. Karena semua struktur turunan (undistort, grid, BoW, map point slot, KeyFrame, map
point) dibangun dari `mvKeys`/`mDescriptors`/`N`, fitur dinamis otomatis nggak bakal pernah
masuk tracking, optimisasi, keyframe, maupun map. Jadi LocalMapping/Optimizer/LoopClosing
**nggak perlu disentuh**. Deteksi dinamis juga dikeluarin dari daftar deteksi yang dipakai
buat object landmark.

---

## 1. Desain inti (yang wajib dipertahankan waktu porting)

1. **Satu titik filter: di `Frame`, setelah extraction, sebelum `N` dihitung.**
   Ini titik paling hulu di mana keypoint udah ada tapi belum dipakai siapa-siapa. Filter di
   hilir (misalnya cuma di `CreateNewMapPoints`) masih bikin fitur dinamis ikut ke pose
   estimation, dan butuh nyimpen deteksi di KeyFrame lintas thread.
2. **Keypoint dan descriptor dibuang barengan.** Indeks `mvKeys[i]` ↔ `mDescriptors.row(i)`
   harus tetap sinkron. Kalau cuma salah satu yang dibuang, matching-nya rusak diam-diam.
3. **Representasi tunggal = mask biner seukuran gambar.** Mode bbox, mode segmentasi, dan
   dilation semuanya diselesaikan waktu bikin mask. `Frame` cukup ngecek
   `mask.at<uchar>(round(y), round(x))`. Simpel, O(1) per keypoint, dan gampang dites.
4. **Deteksi harus tersedia SEBELUM `Frame` dibuat.** Di kode aslinya, deteksi baru
   di-assign setelah `Frame(...)`. Urutan ini harus dibalik.
5. **Parameter default di constructor `Frame` = `cv::Mat()` (kosong) = nggak ada filter.**
   Jadi semua pemanggil lain (relocalization, tool lain, dll.) tetap jalan tanpa perubahan.
6. **Deteksi dinamis jangan dipakai buat landmark objek.** Kalau sistem target punya object
   mapping (kayak OA-SLAM), keluarin deteksi dinamis dari daftar deteksi yang dipakai di situ.
   Kalau nggak, mereka bakal bikin track kosong, karena map point di bbox-nya udah nggak ada.

---

## 2. Checklist investigasi di repo target (lakukan dulu sebelum ngoding)

Cari dan catat padanan hal-hal ini:

| Yang dicari | Di OA-SLAM ada di | Catatan |
|---|---|---|
| Tempat deteksi masuk ke sistem | `Examples/oa-slam.cc` → `System::TrackMonocular(im, t, detections)` → `Tracking::GrabImageMonocular(...)` | Pastikan deteksi punya `category_id`, `score`, `bbox` (x1,y1,x2,y2 pixel), dan opsional `mask` (CV_8UC1 seukuran gambar). |
| Tempat `Frame` dibangun | `Tracking::GrabImageMonocular`, dua cabang: `mpIniORBextractor` (belum init) dan `mpORBextractorLeft` | **Dua-duanya** harus dikasih mask. |
| Constructor `Frame` monocular | `src/Frame.cc`, `Frame(const cv::Mat &imGray, ...)` | Cari baris `ExtractORB(0,imGray);` lalu `N = mvKeys.size();`. Filter diselipin di antaranya. |
| Array per-keypoint | `mvKeys`, `mDescriptors`, `mvKeysUn`, `mvuRight`, `mvDepth`, `mvpMapPoints`, `mvbOutlier`, `mGrid` | Pastikan semuanya diturunin dari `mvKeys`/`N` **setelah** titik filter. |
| Copy constructor `Frame` | `Frame::Frame(const Frame &frame)` | Member baru harus ikut di-copy, dengan **urutan initializer sesuai urutan deklarasi** di header. |
| Cara baca setting | `cv::FileStorage fSettings` di constructor `Tracking` | Dipakai buat `DynamicFilter.*`. |
| Folder output global | `output_folder` (extern di `Utils.h`) | Dipakai buat CSV log. |
| Drawer frame | `FrameDrawer::Update` / `DrawFrame` | Buat visualisasi (opsional, tapi berguna banget). |

### Kalau repo target turunan ORB-SLAM3 (bukan ORB-SLAM2)
- Constructor `Frame` monocular punya argumen `GeometricCamera* pCamera` dan `Frame* pPrevF`,
  plus `IMU::Calib`. Titik filternya tetap sama: setelah `ExtractORB(0, imGray, 0, 1000)` (atau
  `0, 0`), sebelum `N = mvKeys.size()`.
- `ORBextractor::operator()` di ORB-SLAM3 **ngembaliin int `monoIndex`** dan punya argumen
  `vLappingArea`. Buat monocular biasa ini nggak masalah. Untuk stereo fisheye (KannalaBrandt),
  `mvKeys` punya bagian "mono" dan "stereo" yang dipisah sama `monoLeft`/`monoRight`. Kalau
  porting ke mode itu, filter harus ngejaga pembagian indeks itu (lebih rumit, hati-hati).
- Ada juga `mvpMapPoints` yang dialokasi di constructor dan `mvbOutlier`, sama kayak ORB-SLAM2.
- Mode stereo/RGB-D punya constructor sendiri. Implementasi di repo ini **cuma monocular**.
  Untuk RGB-D, cara paling gampang: filter `mvKeys`/`mDescriptors` setelah `ExtractORB`, sebelum
  `ComputeStereoFromRGBD`. Untuk stereo: filter kiri pakai mask, dan kanan sebaiknya juga
  (pakai mask yang sama, karena baseline-nya kecil), sebelum `ComputeStereoMatches`.

---

## 3. Perubahan kode, langkah demi langkah

### 3.1 `Frame.h`: constructor + method + member baru

```cpp
// Constructor for Monocular cameras.
// dynamicMask (optional, CV_8UC1, same size as imGray): non-zero pixels belong to dynamic
// objects. Keypoints falling there are dropped right after extraction.
Frame(const cv::Mat &imGray, const double &timeStamp, ORBextractor* extractor, ORBVocabulary* voc,
      cv::Mat &K, cv::Mat &distCoef, const float &bf, const float &thDepth,
      const cv::Mat &dynamicMask = cv::Mat());

// Remove keypoints (and their descriptors) lying on non-zero pixels of dynamicMask.
// Must be called after ExtractORB and before N / UndistortKeyPoints / grid assignment.
void FilterDynamicKeyPoints(const cv::Mat &dynamicMask);
```

Member baru, taruh **tepat setelah `mvKeysUn`** supaya urutan initializer di copy
constructor gampang dijaga:
```cpp
// Dynamic filtering: keypoints removed because they were on a dynamic object
// (kept only for visualization / logging, never used by tracking or mapping).
std::vector<cv::KeyPoint> mvDynamicKeys;
// Number of keypoints extracted before the dynamic filter was applied.
int mnKeysBeforeDynamicFilter = 0;
```

### 3.2 `Frame.cc`: copy constructor

Tambahin di initializer list, sesuai urutan deklarasi (setelah `mvKeysUn`, sebelum `mvuRight`):
```cpp
mvKeysRight(frame.mvKeysRight), mvKeysUn(frame.mvKeysUn),
mvDynamicKeys(frame.mvDynamicKeys), mnKeysBeforeDynamicFilter(frame.mnKeysBeforeDynamicFilter),
mvuRight(frame.mvuRight),
```
> Penting: `Tracking` nyimpen `mCurrentFrame = Frame(...)` dan `mLastFrame = Frame(mCurrentFrame)`.
> Kalau member baru nggak di-copy, visualisasi/log bakal kosong.

### 3.3 `Frame.cc`: constructor monocular, panggil filternya

```cpp
// ORB extraction
ExtractORB(0,imGray);

// Dynamic filtering: drop features on dynamic objects before anything else sees them,
// so they never reach tracking, keyframes or the map.
mnKeysBeforeDynamicFilter = mvKeys.size();
FilterDynamicKeyPoints(dynamicMask);

N = mvKeys.size();
if(mvKeys.empty())
    return;
UndistortKeyPoints();
// ... sisanya TIDAK diubah
```

### 3.4 `Frame.cc`: implementasi filter

```cpp
void Frame::FilterDynamicKeyPoints(const cv::Mat &dynamicMask)
{
    mvDynamicKeys.clear();
    if(dynamicMask.empty() || mvKeys.empty())
        return;

    CV_Assert(dynamicMask.type() == CV_8UC1);

    vector<cv::KeyPoint> vKeepKeys;
    vKeepKeys.reserve(mvKeys.size());
    cv::Mat keepDescriptors;
    keepDescriptors.reserve(mvKeys.size());

    for(size_t i=0; i<mvKeys.size(); i++)
    {
        const cv::KeyPoint &kp = mvKeys[i];
        const int u = cvRound(kp.pt.x);
        const int v = cvRound(kp.pt.y);
        const bool inside = u>=0 && v>=0 && u<dynamicMask.cols && v<dynamicMask.rows;
        if(inside && dynamicMask.at<uchar>(v,u))
            mvDynamicKeys.push_back(kp);
        else
        {
            vKeepKeys.push_back(kp);
            keepDescriptors.push_back(mDescriptors.row(i));
        }
    }

    if(mvDynamicKeys.empty())
        return;

    mvKeys.swap(vKeepKeys);
    mDescriptors = keepDescriptors;
}
```
Catatan:
- Koordinat yang dicek itu `mvKeys` (**distorted**, koordinat gambar asli), bukan `mvKeysUn`.
  Ini benar, karena bbox/mask deteksi juga di koordinat gambar asli.
- Kalau semua keypoint kebuang, `mvKeys` kosong dan constructor `return` lebih awal, sama
  kayak perilaku aslinya waktu gambarnya tanpa fitur.

### 3.5 `Tracking.h`: member & deklarasi

```cpp
// public getters
std::vector<Detection::Ptr> GetCurrentFrameDynamicDetections() { return current_frame_dynamic_detections_; }
bool IsDynamicFilterEnabled() const { return dyn_filter_enabled_; }

// protected methods
void LoadDynamicFilterSettings(const cv::FileStorage &fSettings);
bool IsDynamicDetection(const Detection::Ptr &det) const;
cv::Mat BuildDynamicMask(const std::vector<Detection::Ptr> &dynamicDetections, const cv::Size &imSize) const;
void LogDynamicFilter(const cv::Mat &dynamicMask);

// members
std::vector<Detection::Ptr> current_frame_dynamic_detections_;
bool dyn_filter_enabled_ = true;
std::unordered_set<int> dyn_classes_ = {0}; // COCO: 0 = person
double dyn_min_score_ = 0.5;
bool dyn_use_mask_ = false;     // false: whole bbox, true: segmentation mask (bbox fallback)
int dyn_dilation_ = 0;          // pixels added around the bbox / mask
int dyn_save_debug_every_ = 0;  // save a debug image every N frames (0 = never)
std::ofstream dyn_csv_;         // per-frame log: <output_folder>/dynamic_filter.csv
```
Include tambahan: `<unordered_set>`, `<fstream>`. Di `.cc` juga butuh
`<experimental/filesystem>` (atau `<filesystem>` kalau C++17 penuh). Linker butuh
`stdc++fs` untuk GCC < 9.

### 3.6 `Tracking.cc`: baca setting (panggil di akhir constructor `Tracking`)

```cpp
    LoadDynamicFilterSettings(fSettings);   // baris terakhir constructor Tracking
}

void Tracking::LoadDynamicFilterSettings(const cv::FileStorage &fSettings)
{
    // Every key is optional: missing keys keep the defaults declared in Tracking.h
    cv::FileNode node = fSettings["DynamicFilter.enabled"];
    if (!node.empty()) dyn_filter_enabled_ = static_cast<int>(node) != 0;

    node = fSettings["DynamicFilter.classes"];
    if (!node.empty()) {
        dyn_classes_.clear();
        if (node.isSeq()) {
            for (auto it = node.begin(); it != node.end(); ++it)
                dyn_classes_.insert(static_cast<int>(*it));
        } else {
            dyn_classes_.insert(static_cast<int>(node));
        }
    }
    node = fSettings["DynamicFilter.minScore"];       if (!node.empty()) dyn_min_score_ = static_cast<double>(node);
    node = fSettings["DynamicFilter.useMask"];        if (!node.empty()) dyn_use_mask_ = static_cast<int>(node) != 0;
    node = fSettings["DynamicFilter.dilation"];       if (!node.empty()) dyn_dilation_ = std::max(0, static_cast<int>(node));
    node = fSettings["DynamicFilter.saveDebugEvery"]; if (!node.empty()) dyn_save_debug_every_ = std::max(0, static_cast<int>(node));

    // Environment override, handy to compare on/off runs with the same yaml
    if (const char* env = std::getenv("OASLAM_DYNAMIC_FILTER"))
        dyn_filter_enabled_ = std::string(env) != "0";

    // ... print semua parameter ke stdout (biar kelihatan di log tiap run)
}
```
> Kalau porting, nama env var-nya boleh diganti (misalnya `SLAM_DYNAMIC_FILTER`), tapi
> **wajib ada cara on/off tanpa recompile**, soalnya itu kunci A/B test.

### 3.7 `Tracking.cc`: klasifikasi & bikin mask

```cpp
bool Tracking::IsDynamicDetection(const Detection::Ptr &det) const
{
    return dyn_filter_enabled_ &&
           det->score >= dyn_min_score_ &&
           dyn_classes_.count(static_cast<int>(det->category_id)) > 0;
}

cv::Mat Tracking::BuildDynamicMask(const std::vector<Detection::Ptr> &dynamicDetections, const cv::Size &imSize) const
{
    if (dynamicDetections.empty())
        return cv::Mat();                                  // kosong = Frame nggak nge-filter

    cv::Mat mask = cv::Mat::zeros(imSize, CV_8UC1);
    const cv::Rect imRect(0, 0, imSize.width, imSize.height);
    for (const auto& det : dynamicDetections) {
        if (dyn_use_mask_ && !det->mask.empty() && det->mask.size() == imSize) {
            cv::Mat detMask;
            cv::compare(det->mask, 0, detMask, cv::CMP_GT);
            mask |= detMask;
        } else {                                           // mode bbox, atau fallback kalau mask nggak ada
            const auto& bb = det->bbox;                    // (x1, y1, x2, y2), inklusif
            cv::Rect r(cv::Point((int)std::floor(bb[0]), (int)std::floor(bb[1])),
                       cv::Point((int)std::ceil(bb[2]) + 1, (int)std::ceil(bb[3]) + 1));
            r &= imRect;                                   // clip ke batas gambar
            if (r.area() > 0)
                mask(r).setTo(255);
        }
    }
    if (dyn_dilation_ > 0) {
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT,
                             cv::Size(2 * dyn_dilation_ + 1, 2 * dyn_dilation_ + 1));
        cv::dilate(mask, mask, kernel);
    }
    return mask;
}
```

### 3.8 `Tracking.cc`: `GrabImageMonocular`, urutan baru (perubahan paling penting)

**Sebelum:**
```cpp
if(mState==NOT_INITIALIZED || mState==NO_IMAGES_YET)
    mCurrentFrame = Frame(mImGray,timestamp,mpIniORBextractor,...);
else
    mCurrentFrame = Frame(mImGray,timestamp,mpORBextractorLeft,...);

current_frame_detections_ = detections;
current_frame_good_detections_.clear();
for (auto det : current_frame_detections_)
    if (det->score > 0.5)
        current_frame_good_detections_.push_back(det);
```

**Sesudah:**
```cpp
// Split detections into dynamic ones (their features are filtered out) and static ones
// (used for object tracks). This must happen BEFORE the Frame is built.
current_frame_detections_ = detections;
current_frame_good_detections_.clear();
current_frame_dynamic_detections_.clear();
for (auto det : current_frame_detections_) {
    if (IsDynamicDetection(det))
        current_frame_dynamic_detections_.push_back(det);
    else if (det->score > 0.5)
        current_frame_good_detections_.push_back(det);   // dinamis TIDAK masuk sini
}
const cv::Mat dynamicMask = BuildDynamicMask(current_frame_dynamic_detections_, mImGray.size());

if(mState==NOT_INITIALIZED || mState==NO_IMAGES_YET)
    mCurrentFrame = Frame(mImGray,timestamp,mpIniORBextractor,mpORBVocabulary,mK,mDistCoef,mbf,mThDepth,dynamicMask);
else
    mCurrentFrame = Frame(mImGray,timestamp,mpORBextractorLeft,mpORBVocabulary,mK,mDistCoef,mbf,mThDepth,dynamicMask);

LogDynamicFilter(dynamicMask);
```
> `mImGray.size()` dipakai sebagai ukuran mask. Pastikan deteksi dihitung di gambar dengan
> resolusi yang **sama** dengan yang masuk ke `Frame`. Kalau sistem target nge-resize gambar
> sebelum tracking, bbox/mask harus di-scale juga.

### 3.9 `Tracking.cc`: log per frame + self-check + debug image

Isinya:
1. **Self-check:** hitung keypoint di `mCurrentFrame.mvKeys` yang masih jatuh di mask →
   `violations`. Harus selalu 0. Kalau > 0, print error ke stderr.
2. **CSV** `<output_folder>/dynamic_filter.csv`, header:
   `frame,timestamp,enabled,n_detections,n_dynamic,kps_before,kps_removed,kps_after,mask_ratio,violations`
   (`mask_ratio` = `countNonZero(mask) / total`). Pakai `std::ofstream` sendiri dan flush
   tiap baris (`std::endl`), biar datanya tetap aman kalau prosesnya crash.
3. **Debug image** (kalau `saveDebugEvery > 0` dan `frame % N == 0`) ke
   `<output_folder>/dynamic_debug/%06d.png`: area mask di-overlay merah 40%, bbox dinamis merah,
   keypoint yang lolos titik hijau, keypoint yang dibuang silang merah, plus header teks
   `frame | kept | removed | violations` di atas strip hitam.

> **Jebakan di OA-SLAM:** helper `FileManager` bawaan otomatis nulis header
> `n_frame,duration_ms` waktu file pertama kali dibuka, dan itu bikin CSV-nya rusak. Cek
> dulu helper logging di repo target sebelum dipakai.

Kode lengkapnya ada di `src/Tracking.cc`, fungsi `Tracking::LogDynamicFilter`.

### 3.10 `FrameDrawer`: visualisasi live (opsional)

- `FrameDrawer.h`: member `vector<cv::KeyPoint> mvDynamicKeys;` dan `int mnDynamicRemoved = 0;`
- `Update()`: `mvDynamicKeys = pTracker->mCurrentFrame.mvDynamicKeys;` (di bawah mutex yang sama
  dengan `mvCurrentKeys`).
- `DrawFrame()`: copy `mvDynamicKeys` ke variabel lokal **di dalam scope mutex**, set
  `mnDynamicRemoved = vDynamicKeys.size();`, lalu gambar tiap keypoint pakai
  `cv::drawMarker(im, kp.pt, cv::Scalar(0,0,255), cv::MARKER_TILTED_CROSS, 6, 1);`
- `DrawTextInfo()`: tambahin `" | DYN removed: " << mnDynamicRemoved`. Jangan baca
  `mvDynamicKeys` di sini, karena dia dipanggil di luar mutex dan bisa kena race.
- Deteksi dinamis juga di-push ke `detections_widgets_` dengan warna `(0,0,255)` dan tebal 3.

### 3.11 Config yaml (tambahin di semua file kamera)

```yaml
#--------------------------------------------------------------------------------------------
# Dynamic Filter Parameters
#--------------------------------------------------------------------------------------------
DynamicFilter.enabled: 1          # 0 = mati
DynamicFilter.classes: [0]        # COCO id kelas dinamis (0 = person)
DynamicFilter.minScore: 0.5       # score minimum biar deteksi dianggap dinamis
DynamicFilter.useMask: 0          # 0 = seluruh bbox, 1 = mask segmentasi (fallback bbox)
DynamicFilter.dilation: 0         # margin tambahan (pixel)
DynamicFilter.saveDebugEvery: 0   # simpan debug image tiap N frame (0 = off)
```

### 3.12 Yang **tidak** diubah (dan memang nggak perlu)
`ORBextractor` (parameter `_mask`-nya emang nggak dipakai di ORB-SLAM2, dan sengaja dibiarkan),
`KeyFrame`, `LocalMapping`, `Optimizer`, `LoopClosing`, `MapPoint`, `ORBmatcher`,
constructor `Frame` stereo/RGB-D. Semuanya otomatis "bersih" karena sumbernya (`Frame`) udah
difilter.

---

## 4. File baru buat verifikasi (porting juga, biar bisa dibuktiin)

| File | Fungsi |
|---|---|
| `Examples/test_dynamic_filter.cc` + target CMake `test_dynamic_filter` | Test unit tanpa dataset (lihat 5.1). |
| `scripts/analyze_dynamic_filter.py <run_dir>` | Ngerangkum `dynamic_filter.csv`. Exit 1 kalau ada violation, atau kalau ada deteksi dinamis tapi nggak ada keypoint yang dibuang, atau kalau filter OFF tapi ada keypoint yang dibuang. |
| `scripts/verify_dynamic_filter.sh <dataset_dir> <camera.yaml>` | 1 run OFF + 1 run ON di satu sequence, ngecek CSV, ngeprint ATE/RPE (evo). |
| `scripts/ab_benchmark_dynamic_filter.sh [nruns]` | Benchmark A/B multi-run di semua dataset. OFF/ON diselang-seling, resumable (marker `DONE`), cuma nyimpen file yang perlu, satu baris per run di `ab_runs.csv`. |
| `scripts/summarize_ab_dynamic_filter.py ab_runs.csv` | Tabel median/mean±std ATE, RPE, frame untracked, % perubahan, dan p-value Mann-Whitney (ON < OFF). |

CMake:
```cmake
add_executable(test_dynamic_filter Examples/test_dynamic_filter.cc)
target_link_libraries(test_dynamic_filter ${PROJECT_NAME})
```

---

## 5. Cara membuktikan filternya bekerja (urut dari paling murah)

### 5.1 Test unit
Bikin 2 bagian:
- **Bagian A (fungsi filter murni):** bikin `Frame ref` tanpa mask, terus
  `Frame a(ref); a.FilterDynamicKeyPoints(mask);` dengan mask sintetis (kotak di tengah
  gambar). Cek: jumlah dibuang == jumlah keypoint `ref` di dalam mask, keypoint + descriptor
  yang lolos **identik isi & urutan** dengan subset `ref` di luar mask, dan mask kosong nggak
  buang apa-apa.
- **Bagian B (constructor penuh):** `Frame filt(..., mask)`. Cek: 0 keypoint lolos di mask,
  `kept + removed == mnKeysBeforeDynamicFilter`, semua array per-keypoint berukuran `N`
  (`mDescriptors.rows`, `mvKeysUn`, `mvpMapPoints`, `mvbOutlier`, `mvuRight`), dan grid cuma
  ngereferensi indeks < N yang di luar mask.
- `ORBVocabulary*` boleh `nullptr` (cuma disimpan), dan `distCoef` diisi nol.

> **Jebakan:** ORB extractor ORB-SLAM2 **nggak deterministik**. Dua extraction di gambar yang
> sama bisa beda ±3 keypoint. Jadi **jangan** bandingin dua `Frame` yang di-extract terpisah buat
> ngecek kesamaan persis. Bandingin di atas extraction yang sama (Bagian A).

### 5.2 Log per frame dari run beneran
`analyze_dynamic_filter.py <run>` harus nunjukin `violations = 0` di semua frame.
`n_dynamic > 0` di frame yang ada orangnya, dan deteksi dengan score di bawah threshold atau
kelas statis nggak dihitung sebagai dinamis.

### 5.3 Visual
Debug image atau viewer live: semua silang merah ada di area merah, dan nggak ada titik hijau
di dalamnya.

### 5.4 Dampak ke trajektori (A/B)
Jalanin OFF vs ON di sequence yang sama, **minimal 5 run per mode** (monocular SLAM itu
non-deterministik, dan variansi antar run bisa 2×). Bandingin median, dan laporin p-value.

---

## 6. Hasil & pelajaran dari implementasi pertama (WAJIB dibaca sebelum porting)

Benchmark A/B di repo ini berhenti di **3 dari 5 run** per mode (12 dataset TUM/BONN,
mode bbox, kelas person). Hasilnya:

| dataset | ATE median OFF → ON [m] | perubahan |
|---|---|---|
| fr3_walking_xyz | 0.300 → 0.266 | −11% |
| fr3_walking_half | 0.347 → 0.311 | −10% |
| fr3_walking_rpy | 0.168 → 0.182 | +8% |
| fr3_sitting_xyz | 0.304 → 0.311 | +2% |
| fr2_desk_w_person | 0.644 → 0.790 | +23% |
| bonn_crowd | 0.065 → 0.067 | +3% |
| bonn_person_track | 0.212 → 0.416 | +97% |
| fr1_desk2 / fr1_room / fr2_pioneer (kontrol, hampir tanpa orang) | ±1–8% | noise |
| **fr3_walking_static, bonn_crowd2** | **ON gagal inisialisasi di 3/3 run** | — |

Nggak ada yang p-value-nya < 0.2. **Jangan klaim implementasi ini udah ningkatin akurasi.**
Pelajaran yang harus dibawa ke repo lain:

1. **Mode bbox bisa bikin inisialisasi monocular gagal total.** Mask nutup ±31–34% gambar di
   `walking_static`/`bonn_crowd2`, jadi fitur yang tersisa nggak cukup buat Initializer.
   Opsi perbaikan (belum diimplementasi):
   - matiin filter (atau pakai mask segmentasi aja) selama `mState == NOT_INITIALIZED`,
   - default ke `useMask: 1` + `dilation: 5–10` (buang ±13% keypoint vs ±30% di mode bbox),
   - naikin `ORBextractor.nFeatures` di frame yang `mask_ratio`-nya tinggi, atau
   - bikin extractor nyebar fitur ke area di luar mask (pakai `_mask` di quadtree ORB).
2. **Evaluasi ATE di pipeline lama punya bug:** frame yang untracked ditulis sebagai pose
   identity dan **ikut dihitung** di `evo_ape`. Itu bikin ATE nggak murni ngukur akurasi
   (contoh: `walking_static` OFF ATE 0.025 padahal 71% frame-nya untracked). Waktu porting:
   **buang pose identity/untracked sebelum evo, dan laporin tracking rate sebagai metrik
   terpisah.**
3. **Kelas ≠ gerak.** Orang yang duduk diam tetap dibuang fiturnya (`sitting_xyz` kehilangan
   46% keypoint tanpa untung apa-apa). Tahap berikutnya yang masuk akal: cek gerak (residual
   epipolar / optical flow / reprojection) di dalam bbox, dan cuma filter kalau objeknya
   beneran gerak. Tempatnya di `IsDynamicDetection()`. Waktu itu kirim juga info frame
   sebelumnya.
4. **`classes_to_ignore` di OA-SLAM ngebuang deteksi sebelum Tracking.** Kalau person ada di
   situ, filter dinamis nggak bakal lihat deteksinya. Cek mekanisme serupa di repo target.
5. **Build dir:** di repo ini `build/` ternyata di-config buat repo lain. Selalu cek
   `CMAKE_HOME_DIRECTORY` di `CMakeCache.txt` sebelum `make`.

---

## 7. Urutan kerja yang disarankan buat agent di repo lain

1. Lakukan investigasi bagian 2. Catat padanan tiap titik, terutama di mana deteksi dibuat
   relatif terhadap `Frame`.
2. Implementasi 3.1–3.4 (Frame) → build → bikin & jalanin test unit (5.1) dulu.
3. Implementasi 3.5–3.9 (Tracking) + yaml 3.11 → build → jalanin 1 sequence pendek dengan
   `saveDebugEvery: 10` → cek CSV (`violations = 0`) dan debug image-nya.
4. Visualisasi 3.10 (opsional).
5. Pertimbangkan perbaikan 6.1 (inisialisasi) dan 6.2 (evaluasi) **sebelum** ngabisin jam-jaman
   buat benchmark.
6. A/B multi-run (≥ 5 run per mode), laporin median + p-value + tracking rate.
