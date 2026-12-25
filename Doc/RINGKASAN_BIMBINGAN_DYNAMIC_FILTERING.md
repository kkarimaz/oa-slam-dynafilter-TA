# Ringkasan untuk bimbingan: dynamic filtering di OA-SLAM

Per 25 Desember 2026. Semua angka dari Jetson AGX Xavier, YOLOv8n-seg TensorRT FP16 input 640, SLAM monokular.
Hasil utamanya campaign 375 run di bagian 5.2. Uji A dan B (bagian 4-5.1) adalah uji kecil untuk memilih setting.

## 1. Kesimpulan

Dari campaign (375 run, 12 sekuens, bagian 5.2):

1. **Filter dinamis tidak terbukti memperbaiki ATE maupun tracking** dibanding OA-SLAM asli (filter OFF). Di Bonn,
   tracking malah cenderung lebih baik tanpa filter, tapi tidak signifikan setelah koreksi.
2. **Kuantisasi tidak terbukti mengubah akurasi SLAM.** Tidak ada selisih ATE yang signifikan antara FP32, FP16, INT8,
   dan CPU.
3. **INT8 paling hemat** (deteksi 29,6 ms, 1,13 J per frame), tapi selisihnya dengan FP16 kecil. Perbedaan besar ada di
   GPU vs CPU: sekitar 10 FPS vs 3 FPS.
4. **Sistemnya belum real-time 30 FPS**, dan sebagian besar waktunya bukan di deteksi.

Dari uji pemilihan setting (bagian 4-5.1):

5. **Membuang seluruh bbox orang merusak SLAM.** Di 2 dari 3 sekuens SLAM tidak pernah mulai (0 dari 5 run). Kalau
   memfilter, pakai mask segmentasi.
6. **`SkipDuringInit` memperbaiki inisialisasi, bukan ATE.**
7. **Cek gerak tidak lebih baik dari filter biasa**, jadi tidak dipakai di campaign.

**ATE kita banyak dipengaruhi skala, bukan cuma bentuk trajektori.** Di `walking_xyz`, ATE 0,27-0,30 m hampir sama dengan
ATE kamera yang dianggap diam (bagian 3.2). Cara pelaporannya masih perlu diputuskan (bagian 7).

## 2. Apa yang dibandingkan

| Mode | Yang dilakukan |
|---|---|
| **OFF** | OA-SLAM asli. Semua fitur ORB dipakai, termasuk yang ada di badan orang |
| **Filter biasa, bbox** | Semua fitur di dalam kotak deteksi orang dibuang, termasuk background di dalam kotak |
| **Filter biasa, mask** | Yang dibuang cuma fitur di siluet orang (mask segmentasi) |
| **Mask + `SkipDuringInit`** | Seperti mask, tapi filter baru aktif setelah peta pertama jadi |
| **Cek gerak** | Seperti mask + `SkipDuringInit`, tapi orang hanya difilter kalau terdeteksi bergerak |

- **Filter biasa** menganggap semua orang dinamis, walaupun sedang duduk atau berdiri diam.
- **Cek gerak** hanya membuang orang yang sedang bergerak. Cara kerjanya ada di bagian 2.1.
- **Inisialisasi** adalah saat SLAM monokular membuat peta pertama dari dua frame. Kalau terlalu banyak fitur dibuang di
  tahap ini, peta gagal dibuat atau kualitasnya jelek.
- ORB-SLAM2 sendiri sudah membuang titik yang geraknya tidak cocok dengan gerak kamera (outlier rejection). Karena itu
  OFF tidak otomatis jelek di sekuens dinamis.

### 2.1 Apa itu cek gerak

Deteksi YOLO cuma bilang "ini orang", bukan "ini bergerak". Cek gerak menambahkan pertanyaan kedua: **apakah fitur di
badan orang ini bergerak berbeda dari background?**

Membandingkan posisi piksel saja tidak cukup, karena kameranya juga bergerak: tembok pun bergeser di gambar. Karena itu
patokannya adalah gerak background, yang diasumsikan diam di dunia nyata.

**Langkahnya di setiap frame:**

1. **Pilih kandidat.** Deteksi kelas orang dengan skor minimal 0,5.
2. **Bagi fitur ORB** menjadi dua: yang ada di area orang, dan sisanya (background).
3. **Cocokkan dengan frame sebelumnya.** Tiap fitur dicari pasangannya dalam radius 40 px. Hasilnya, pergeseran tiap fitur
   dalam piksel.
4. **Hitung gerak background.** Diambil median pergeserannya. Kalau background bergeser minimal 1 px, dihitung juga
   fundamental matrix (RANSAC), yaitu aturan geometri yang dipenuhi titik diam ketika kamera bergerak.
5. **Uji tiap orang.** Dinilai bergerak kalau salah satu terpenuhi:

   | Uji | Dinilai bergerak kalau |
   |---|---|
   | Pergeseran | Median pergeseran orang beda dari background lebih dari 2 px (atau 50% pergeseran background, mana yang lebih besar) |
   | Epipolar | Median error terhadap fundamental matrix lebih dari 2 px (atau 3x error background, mana yang lebih besar) |

   Dua uji ini saling melengkapi: uji epipolar tidak bisa melihat gerak yang searah garis epipolar, dan tidak bisa
   dipakai kalau kamera hampir diam.
6. **Haluskan antar frame.** Keputusan baru berbobot 0,4 dan riwayatnya 0,6, supaya status orang tidak berubah-ubah tiap
   frame. Nilai akhir minimal 0,5 berarti dinamis.
7. **Terapkan.** Orang dinamis: fitur di mask-nya dibuang dan dia tidak masuk peta objek. Orang diam: fiturnya dipakai
   seperti benda biasa, dan dia bisa masuk peta objek.

**Kalau datanya kurang** (fitur orang yang cocok di bawah 8, atau background di bawah 15), keputusan sebelumnya dipakai.
Orang yang baru muncul dianggap dinamis dulu, supaya aman. Di uji B kasus ini jarang, sekitar 1% deteksi orang.

**Contoh:** kamera bergeser, background bergeser 5 px. Orang yang duduk ikut bergeser sekitar 5 px, jadi dinilai diam.
Orang yang berjalan bergeser 12 px, bedanya 7 px dan melebihi batas 2,5 px, jadi dinilai bergerak.

**Kelebihan:** fitur yang tersisa lebih banyak, karena orang yang duduk atau berdiri diam tidak dibuang.

**Kelemahan:**
- Keputusannya per orang, bukan per bagian badan. Orang duduk yang cuma menggerakkan tangan bisa dinilai diam, dan fitur
  di tangannya ikut dipakai.
- Orang yang bergerak pelan bisa lolos, karena geraknya di bawah batas 2 px per frame.
- Orang yang awalnya diam lalu berjalan bisa terlambat terdeteksi sekitar satu frame akibat penghalusan.
- Orang yang jaraknya jauh berbeda dari background bisa dinilai bergerak padahal diam, karena benda dekat memang bergeser
  lebih banyak di gambar (parallax).
- Kalau background yang kelihatan sedikit, patokannya jadi lemah.

**Switch:** `DynamicFilter.motionCheck: 0/1` di YAML kamera, atau env var `OASLAM_DYNAMIC_MOTION=0/1`. Saat ini baru ada di
repo `dynamic-filter-oaslam`.

### 2.2 Nama teknik yang dipakai cek gerak

Gabungan langkahnya tidak punya satu nama resmi. Idenya sejenis dengan **moving consistency check** di DS-SLAM [1], dan
tiap komponennya teknik yang sudah umum:

| Langkah (bagian 2.1) | Nama teknik |
|---|---|
| 3. Mencocokkan fitur | ORB descriptor matching (jarak Hamming) dengan ratio test 0,8 |
| 4. Mencari aturan gerak background | Estimasi fundamental matrix `F` dengan RANSAC |
| 5. Uji epipolar | Epipolar constraint (`p2^T F p1 = 0`), error-nya diukur dengan Sampson distance |
| 5. Uji pergeseran | Perbandingan median pergeseran fitur (tidak punya nama khusus) |
| 6. Menghaluskan keputusan | Exponential moving average (EMA), alpha 0,4 |

**Beda dengan moving consistency check di DS-SLAM** (dicek ke papernya, bagian III-C dan III-D):

| | DS-SLAM | Cek gerak kita |
|---|---|---|
| Pencocokan titik | Optical flow piramida; pasangan di tepi gambar atau yang blok 3x3-nya terlalu beda dibuang | Descriptor ORB |
| Fundamental matrix | RANSAC; papernya tidak menyebut titik di badan orang dikeluarkan dulu | RANSAC, cuma dari titik di luar area orang |
| Ukuran error | Jarak titik ke garis epipolar | Sampson distance |
| Orang dinilai bergerak kalau | Ada sejumlah titik bergerak di dalam siluetnya | Median error semua titiknya melewati batas |
| Uji beda pergeseran | Tidak disebutkan | Ada, untuk kamera yang hampir diam dan gerak searah garis epipolar |
| Penghalusan antar frame | Tidak disebutkan | Ada (EMA) |
| Segmentasi | SegNet | YOLOv8n-seg |
| Kalau orang bergerak | Semua fitur di siluetnya dibuang | Sama |

Jadi cek gerak kita **serupa, bukan implementasi DS-SLAM**. Usulan kalimat untuk skripsi:

> Pengecekan gerak dilakukan berdasarkan epipolar constraint, serupa dengan moving consistency check pada DS-SLAM [1],
> dengan tambahan perbandingan pergeseran fitur terhadap background dan penghalusan temporal.

### 2.3 Hasil penelitian lain

**DynaSLAM [2] punya uji monokular di sekuens TUM.** Untuk kamera monokular, DynaSLAM cuma memakai segmentasi (Mask R-CNN),
tanpa cek gerak, jadi setara dengan **filter biasa** kita. Cek geometrinya hanya dipakai untuk RGB-D karena butuh depth.
Hasilnya (Tabel IV di paper):

| Sekuens | ORB-SLAM, ATE | ORB-SLAM, ter-track | DynaSLAM monokular, ATE | DynaSLAM monokular, ter-track |
|---|---|---|---|---|
| `walking_halfsphere` | 0,017 m | 87,16% | 0,021 m | 97,84% |
| `walking_xyz` | 0,012 m | 57,63% | 0,014 m | 87,37% |
| `desk_with_person` | 0,006 m | 95,30% | 0,008 m | 97,07% |
| `sitting_xyz` | 0,007 m | 91,44% | 0,013 m | 100,00% |

- **Di monokular, filter mereka juga tidak menurunkan ATE.** Keuntungannya di persentase ter-track. Menurut penulisnya,
  ATE sedikit lebih besar karena trajektori yang ter-track lebih panjang.
- Pola di `walking_xyz` kita searah: filter biasa menaikkan ter-track (91% ke 97% di uji A), ATE tidak membaik.
- **Yang beda:** di DynaSLAM filter selalu mempercepat inisialisasi, sedangkan di kita filter bisa membuat inisialisasi
  gagal (`bonn_crowd2`, yang tidak diuji di paper itu).
- **Angka ATE-nya jangan dibandingkan langsung dengan punya kita.** Papernya tidak menyebut apakah skala dikoreksi untuk
  hasil monokular. ATE 0,01-0,02 m sulit dicapai tanpa itu, jadi kemungkinan besar dikoreksi.

**DS-SLAM [1] melaporkan ATE turun sampai 97,91%** dibanding ORB-SLAM2, tapi sistemnya memakai data RGB-D (ada depth), jadi
hasil itu tidak bisa dijadikan patokan untuk sistem monokular. Di sekuens yang orangnya cuma sedikit bergerak
(`sitting_static`), perbaikannya juga tidak jelas, karena ORB-SLAM2 sudah bisa menanganinya.

## 3. Cara membaca metrik

| Metrik | Arti |
|---|---|
| **Mulai** | Jumlah run yang berhasil inisialisasi |
| **Ter-track** | Persentase frame yang dapat pose. Makin tinggi makin baik |
| **ATE** | RMSE error posisi global, alignment SE(3) tanpa koreksi skala (`evo_ape -a`). Makin rendah makin baik |
| **RPE** | RMSE error gerak antar frame (delta 1). Makin rendah makin baik |
| **ATE skala** | ATE setelah skala dikoreksi (Sim(3)). Dihitung dengan script sendiri, **cuma untuk diagnosis** |

ATE hanya dihitung dari frame yang ter-track, jadi **harus dibaca bareng persentase ter-track**. Contoh: satu run OFF di
`bonn_crowd2` punya ATE 0,008 m, padahal cuma 1,5% frame yang ter-track.

Semua angka di tabel adalah median, dengan rentang min-maks untuk ATE.

### 3.1 Apa itu koreksi skala

Satu kamera tanpa depth tidak bisa tahu jarak asli. Kamera yang geser 10 cm di depan benda dekat kelihatan sama dengan
kamera yang geser 1 m di depan benda 10x lebih jauh dan 10x lebih besar. Jadi SLAM monokular tahu **bentuk** gerakannya,
tapi tidak tahu **berapa meter**. Skalanya ditentukan saat inisialisasi dan bisa beda di tiap run.

| Cara | Yang disesuaikan ke ground truth | Yang diukur |
|---|---|---|
| `-a` (protokol kita) | posisi dan arah | bentuk dan ukuran |
| `-as` (koreksi skala) | posisi, arah, dan ukuran | bentuk saja |

Koreksi skala mengalikan seluruh trajektori dengan satu angka supaya paling cocok dengan ground truth. Contoh dari uji A,
`walking_xyz`:

| Run | Dikali | ATE `-a` | ATE setelah koreksi | Artinya |
|---|---|---|---|---|
| OFF run 5 | 3,6 | 0,221 m | 0,028 m | Bentuknya bagus, ukurannya terlalu kecil |
| mask run 1 | 8,6 | 0,287 m | 0,217 m | Ukuran salah, bentuknya juga kurang bagus |
| mask + skip run 4 | 0,006 | 18,088 m | 0,282 m | Ukuran sekitar 170x terlalu besar, bentuknya tetap jelek |

Kekurangan `-as`: dia menyembunyikan kesalahan skala, padahal skala penting kalau hasilnya dipakai untuk robot atau AR.

### 3.2 Pembanding: ATE kalau kamera dianggap diam

Kalau SLAM menganggap kamera tidak bergerak sama sekali, ATE-nya sama dengan sebaran posisi kamera asli dari titik
tengahnya. Hasil yang mendekati angka ini belum bisa disebut bagus.

| Sekuens | ATE kamera diam | ATE `-a` uji A, OFF / mask |
|---|---|---|
| `walking_xyz` | 0,28-0,30 m | 0,266 / 0,285 m |
| `walking_static` | 0,02 m | 0,121 / 0,181 m |
| `bonn_crowd2` | 0,07-0,09 m | 0,081 / 0,142 m (1 run) |

(Dihitung di frame yang ter-track, jadi sedikit beda per run. Satu run OFF Bonn yang cuma ter-track 1,5% tidak dihitung.)

- **`walking_xyz`:** trajektori yang terlalu kecil otomatis mentok di sekitar 0,30 m. Selisih kecil antar mode di sekitar
  angka itu hampir tidak berarti.
- **`walking_static`:** kameranya hampir tidak bergerak, jadi ATE setelah koreksi (0,018-0,019 m) juga setara dengan
  kamera diam. Di sekuens ini koreksi skala tidak membantu membedakan mode.

## 4. Uji A: OFF vs bbox vs mask vs mask + SkipDuringInit

Repo ini, 3 sekuens x 4 mode x 5 run = 60 run, semuanya selesai tanpa crash.

| Sekuens | Mode | Mulai | Ter-track | ATE (m) | RPE (m) | ATE skala (m) |
|---|---|---|---|---|---|---|
| `walking_xyz` | OFF | 5/5 | 91% | 0,266 (0,204-0,284) | 0,016 | 0,082 |
| | bbox | 5/5 | 92% | 3,247 (2,380-4,596) | 0,215 | 0,189 |
| | mask | 5/5 | 97% | 0,285 (0,284-0,287) | 0,016 | 0,205 |
| | mask + skip | 5/5 | 96% | 0,299 (0,146-18,088) | 0,011 | 0,282 |
| `walking_static` | OFF | 5/5 | 93% | 0,121 (0,046-0,545) | 0,009 | 0,019 |
| | bbox | 0/5 | 0% | - | - | - |
| | mask | 5/5 | 89% | 0,181 (0,135-0,201) | 0,012 | 0,018 |
| | mask + skip | 5/5 | 93% | 0,113 (0,022-0,566) | 0,018 | 0,018 |
| `bonn_crowd2` | OFF | 5/5 | 58% | 0,081 (0,008-2,136) | 0,024 | 0,069 |
| | bbox | 0/5 | 0% | - | - | - |
| | mask | 2/5 | 0% | 0,142 (1 run) | 0,018 | 0,053 |
| | mask + skip | 5/5 | 19% | 0,063 (0,012-0,076) | 0,012 | 0,053 |

**bbox vs mask.** bbox menutup rata-rata 30-35% gambar, mask 20-26%. bbox gagal total di dua sekuens. Di `walking_xyz`,
kelima run bbox skalanya meleset jauh.

**Efek `SkipDuringInit` terhadap mask:**
- `walking_static`: peta pertama jadi di sekitar frame 51, sebelumnya 80. Ter-track naik dari 89% ke 93%. Median ATE turun
  dari 0,181 ke 0,113 m, tapi tidak signifikan dan rentangnya lebih lebar.
- `bonn_crowd2`: semua run berhasil mulai, tapi ter-track cuma 2-67%. ATE 0,063 m dihitung dari jauh lebih sedikit frame
  dibanding OFF, jadi bukan bukti lebih akurat.
- `walking_xyz`: tidak membantu. Satu run ATE-nya 18 m karena skalanya meleset.

**Statistik.** Mann-Whitney dengan koreksi Holm untuk 15 perbandingan: tidak ada selisih ATE yang signifikan. Kegagalan
bbox tetap jelas dari jumlah run yang tidak pernah mulai.

## 5. Uji B: OFF vs filter biasa vs cek gerak

Repo `dynamic-filter-oaslam`, karena cek gerak baru ada di sana. Kedua mode filter memakai mask + `SkipDuringInit`, jadi
bedanya cuma cek gerak. 3 sekuens x 3 mode x 5 run = 45 run, semuanya selesai tanpa crash dan semuanya berhasil mulai.

| Sekuens | Mode | Ter-track (min-maks) | ATE (m) | RPE (m) | ATE skala (m) | Run dengan ATE > 1 m |
|---|---|---|---|---|---|---|
| `walking_xyz` | OFF | 94% (92-99) | 0,295 (0,281-30,638) | 0,021 | 0,216 | 2 |
| | filter biasa | **97%** (95-99) | 0,334 (0,207-6,469) | 0,034 | 0,279 | 1 |
| | cek gerak | 95% (84-98) | 0,264 (0,248-0,284) | 0,013 | 0,174 | 0 |
| `walking_static` | OFF | 93% (83-94) | 0,084 (0,050-0,104) | 0,011 | 0,019 | 0 |
| | filter biasa | 93% (69-93) | 0,102 (0,020-0,226) | 0,013 | 0,019 | 0 |
| | cek gerak | 90% (54-92) | 0,100 (0,087-1,880) | 0,010 | 0,018 | 1 |
| `bonn_crowd2` | OFF | 58% (4-70) | 0,071 (0,028-0,130) | 0,013 | 0,064 | 0 |
| | filter biasa | **64%** (57-74) | 0,069 (0,066-0,077) | 0,007 | 0,056 | 0 |
| | cek gerak | 49% (3-52) | 0,055 (0,014-0,066) | 0,018 | 0,048 | 0 |

**Efek cek gerak:**
- **Fitur yang dibuang jauh lebih sedikit di TUM.** Di `walking_xyz` sekitar 8%, dibanding 18-21% dengan filter biasa,
  karena cuma 41% deteksi orang yang dinilai bergerak (33% di `walking_static`). Di `bonn_crowd2` 87% dinilai bergerak,
  jadi hasilnya lebih dekat ke filter biasa.
- **Tracking tidak membaik.** Median ter-track-nya di bawah filter biasa di ketiga sekuens. Di `bonn_crowd2`, dua run
  cuma ter-track 3% dan 9%.
- **`walking_xyz`: ada sinyal positif, tapi lemah.** Tidak ada run yang skalanya meledak dan ATE setelah koreksi skala
  paling rendah. Tapi pola ini tidak terulang di `walking_static`, yang satu run-nya meledak (1,88 m).
- **ATE rendah di `bonn_crowd2` (0,055 m) menyesatkan.** Angka itu dihitung dari lebih sedikit frame, dan dua ATE
  terendahnya berasal dari run yang hampir tidak ter-track.
- **Tambahan waktu** sekitar 6-13 ms per frame.

**Efek filter biasa dibanding OFF:** ter-track lebih tinggi di `walking_xyz` dan `bonn_crowd2`, sama di `walking_static`.
Di `bonn_crowd2` hasilnya juga lebih konsisten: run terburuknya 57%, sedangkan OFF 4%. ATE tidak membaik. Pola ini searah
dengan DynaSLAM monokular (bagian 2.3). Selisih ter-track ini belum diuji statistik, dan
untuk Bonn perlu hati-hati karena variasi antar run-nya besar (bagian 5.1).

**Statistik.** Mann-Whitney dengan koreksi Holm untuk 9 perbandingan: tidak ada selisih ATE yang signifikan (p terkecil
setelah koreksi 0,14).

**Angka uji A dan B jangan dibandingkan langsung.** Implementasi filternya beda: di repo ini fitur dibuang saat ekstraksi
(margin mask 10 px), di repo lama setelah ekstraksi (margin 5 px). Bandingkan antar mode di dalam satu uji saja.

### 5.1 Uji tambahan: margin mask di `bonn_crowd2`

Di `bonn_crowd2`, mask + `SkipDuringInit` cuma ter-track 19% (2-67%) di repo ini, tapi 64% (57-74%) di repo lama. Untuk
mengecek apakah margin mask penyebabnya, margin 10 px dan 5 px dibandingkan di repo ini, 5 run per setting, bergantian.

| Margin | Ter-track tiap run | Median ter-track | ATE (m) |
|---|---|---|---|
| 10 px | 0,4%, 43%, 50%, 52%, 53% | 50% | 0,068 (0,005-0,076) |
| 5 px | 4%, 50%, 53%, 69%, 77% | 53% | 0,063 (0,033-0,076) |

- **Margin tidak terbukti jadi penyebab.** Kedua setting hampir sama, dan masing-masing punya satu run yang gagal.
- **Variasi antar run di sekuens ini sangat besar.** Setting 10 px yang sama persis menghasilkan median 19% di uji A dan
  50% di uji ini. Jadi 5 run belum cukup untuk membedakan mode di `bonn_crowd2`, termasuk selisih di uji B.
- Kemungkinan bahwa cara membuang fitur di repo lama lebih stabil belum bisa disingkirkan.

### 5.2 Campaign: presisi dan filter ON/OFF (hasil utama)

Repo ini, 12 sekuens (9 TUM, 3 Bonn), 5 run per mode untuk TUM dan 10 untuk Bonn, total 375 run, 24-25 Desember 2026.
Semua run selesai tanpa crash dan tanpa pengulangan. Semua presisi memakai filter ON (mask + `SkipDuringInit`, margin
10 px), ditambah satu mode FP16 dengan filter OFF. CPU = YOLO di CPU Jetson lewat OpenCV DNN, lainnya TensorRT di GPU.

**ATE `-a` dalam meter, median (min-maks):**

| Sekuens | n | FP32 | FP16 | INT8 | CPU FP32 | FP16, filter OFF |
|---|---|---|---|---|---|---|
| `fr3_sitting_xyz` | 5 | 0,305 (0,296-0,313) | 0,311 (0,305-0,388) | 0,315 (0,311-0,321) | 0,311 (0,303-0,314) | 0,295 (0,270-0,324) |
| `fr3_walking_half` | 5 | 0,449 (0,311-0,469) | 0,445 (0,397-33,441) | 0,445 (0,369-17,570) | 0,445 (0,426-0,447) | 0,441 (0,377-0,863) |
| `fr3_walking_xyz` | 5 | 0,294 (0,279-5,044) | 0,284 (0,249-0,505) | 0,271 (0,209-0,284) | 0,285 (0,277-0,287) | 0,269 (0,219-0,297) |
| `fr2_desk_w_person` | 5 | 1,346 (0,491-1,408) | 1,412 (0,874-215,929) | 1,399 (0,983-1,436) | 1,251 (1,236-1,376) | 1,303 (0,502-1,397) |
| `fr3_walking_static` | 5 | 0,119 (0,066-0,204) | 0,253 (0,029-0,290) | 0,166 (0,087-9,068) | 0,095 (0,074-0,260) | 0,098 (0,022-2,028) |
| `fr3_walking_rpy` | 5 | 0,172 (0,110-0,174) | 0,163 (0,124-0,181) | 0,151 (0,128-0,168) | 0,161 (0,145-0,179) | 0,143 (0,042-0,168) |
| `bonn_crowd` | 10 | 0,097 (0,067-27,455) | 0,139 (0,070-6,907) | 0,175 (0,044-19,106) | 0,068 (0,063-0,089) | 0,081 (0,065-16,767) |
| `bonn_person_track` | 10 | 0,180 (0,022-0,337) | 0,165 (0,024-10,144) | 0,158 (0,042-0,478) | 0,136 (0,035-0,429) | 0,471 (0,123-16,642) |
| `bonn_crowd2` | 10 | 0,050 (0,022-0,074) | 0,069 (0,024-0,123) | 0,066 (0,015-0,073) | 0,072 (0,051-0,079) | 0,099 (0,065-0,299) |
| `fr1_desk2` | 5 | 0,706 (0,598-2,958) | 0,697 (0,156-2,790) | 1,616 (0,510-2,231) | 2,171 (0,677-2,756) | 0,722 (0,408-2,304) |
| `fr1_room` | 5 | 0,484 (0,182-0,536) | 0,458 (0,412-0,493) | 0,476 (0,444-0,617) | 0,442 (0,418-0,468) | 0,446 (0,093-0,504) |
| `fr2_pioneer_slam` | 5 | 1,551 (1,461-1,765) | 1,066 (0,751-1,500) | 1,519 (0,698-1,731) | 1,543 (1,262-1,699) | 1,376 (0,689-1,713) |

**Persentase ter-track, median (min-maks):**

| Sekuens | n | FP32 | FP16 | INT8 | CPU FP32 | FP16, filter OFF |
|---|---|---|---|---|---|---|
| `fr3_sitting_xyz` | 5 | 96% (95-96) | 96% (96-96) | 96% (94-96) | 96% (96-96) | 96% (96-96) |
| `fr3_walking_half` | 5 | 98% (95-100) | 100% (95-100) | 97% (87-100) | 97% (97-99) | 98% (94-100) |
| `fr3_walking_xyz` | 5 | 98% (95-99) | 97% (96-99) | 95% (88-99) | 96% (91-97) | 98% (90-99) |
| `fr2_desk_w_person` | 5 | 97% (97-97) | 97% (97-97) | 97% (97-97) | 97% (97-97) | 97% (97-97) |
| `fr3_walking_static` | 5 | 93% (50-93) | 64% (28-94) | 93% (21-95) | 93% (93-93) | 93% (66-93) |
| `fr3_walking_rpy` | 5 | 88% (9-93) | 91% (87-94) | 86% (79-92) | 82% (65-89) | 87% (1-91) |
| `bonn_crowd` | 10 | 83% (17-98) | 80% (27-97) | 83% (11-93) | 74% (21-97) | 83% (26-98) |
| `bonn_person_track` | 10 | 27% (4-57) | 39% (4-68) | 32% (6-90) | 24% (3-77) | 58% (14-95) |
| `bonn_crowd2` | 10 | 17% (1-73) | 54% (3-71) | 66% (1-79) | 74% (36-84) | 68% (54-78) |
| `fr1_desk2` | 5 | 85% (82-87) | 82% (63-85) | 85% (81-85) | 85% (82-87) | 82% (74-85) |
| `fr1_room` | 5 | 30% (21-35) | 35% (29-50) | 35% (29-54) | 29% (28-30) | 35% (20-37) |
| `fr2_pioneer_slam` | 5 | 50% (45-72) | 44% (6-56) | 49% (22-68) | 72% (44-79) | 44% (22-52) |

**Komputasi, rata-rata 12 sekuens:**

| Metrik | FP32 | FP16 | INT8 | CPU FP32 | FP16, filter OFF |
|---|---|---|---|---|---|
| Waktu frame pertama (ms) | 506 | 468 | 445 | 732 | 471 |
| Waktu per frame, mean (ms) | 99,9 | 100,8 | 96,1 | 323,1 | 97,1 |
| Waktu per frame, median (ms) | 96,6 | 97,5 | 93,3 | 319,3 | 93,4 |
| Waktu deteksi, mean (ms) | 32,8 | 32,3 | 29,6 | 255,6 | 32,3 |
| FPS mean | 10,3 | 10,3 | 10,8 | 3,1 | 10,6 |
| FPS min | 4,6 | 4,8 | 4,9 | 2,3 | 4,8 |
| FPS max | 14,7 | 14,7 | 15,4 | 3,6 | 14,9 |
| CPU rata-rata (%) | 24,2 | 24,0 | 24,7 | 49,6 | 25,0 |
| GPU rata-rata (%) | 20,2 | 19,8 | 19,9 | 0,0 | 21,6 |
| RAM maksimum (MB) | 4996 | 4987 | 4986 | 4672 | 4998 |
| Daya rata-rata (W) | 13,2 | 11,9 | 11,7 | 13,8 | 12,0 |
| Energi per frame (J) | 1,32 | 1,20 | 1,13 | 4,45 | 1,17 |

Waktu per frame = baca gambar + preprocessing + deteksi + SLAM. Daya adalah jumlah sensor di modul Jetson, bukan daya dari
baterai. CPU, GPU, RAM, dan daya diukur untuk seluruh mesin.

**Filter ON vs OFF (FP16):**
- **ATE tidak berbeda signifikan.** Tidak ada bukti filter memperbaiki maupun merusak ATE.
- **Di Bonn, tracking cenderung lebih baik dengan filter OFF**: mediannya lebih tinggi di ketiga sekuens (p = 0,02), tapi
  tidak lagi signifikan setelah koreksi Holm (p = 0,11). Ini uji tambahan, bukan bagian dari uji utama.
- Di `bonn_person_track`, OFF ter-track lebih lama tapi ATE-nya lebih besar. ATE dihitung dari frame yang berbeda, jadi
  dua angka ini harus dibaca bersama.
- Keuntungan filter di `bonn_crowd2` pada uji B **tidak terulang** di sini dengan 10 run.

**Presisi (FP32 / FP16 / INT8 / CPU):**
- **ATE tidak berbeda signifikan** di semua perbandingan. Variasi antar run besar, jadi ini berarti "tidak terdeteksi
  perbedaan", bukan "terbukti sama".
- **GPU vs CPU** adalah perbedaan terbesar: dengan FP16, FPS sekitar 3,3x lebih tinggi dan energi per frame sekitar 3,7x lebih hemat.
- **FP32 ke FP16** menurunkan daya sekitar 1,4 W (konsisten di 12 sekuens), tapi hampir tidak mempercepat deteksi.
- **INT8** punya waktu deteksi dan energi per frame terendah di semua 12 sekuens. Selisihnya dengan FP16 kecil.
- **Belum real-time 30 FPS.** Sekitar dua pertiga waktu per frame ada di luar deteksi, jadi mempercepat YOLO lagi tidak
  banyak membantu.
- **Akurasi deteksi INT8 tetap turun.** Di cek terpisah, INT8 menemukan sekitar 69% objek yang ditemukan FP32 (khusus
  orang 95%).

**Statistik.** Uji utama: stratified rank test (van Elteren) atas ATE di 12 sekuens, koreksi Holm untuk 5 perbandingan.
Tidak ada efek yang bisa diklaim. Jumlah run dengan ATE > 1 m, dari 75 per mode (FP32 / FP16 / INT8 / CPU / filter OFF):
15 / 13 / 16 / 14 / 14. Jadi masalah skala muncul di semua mode.

## 6. Ringkasan efek tiap opsi

Dari uji A dan B. Hasil campaign ada di bagian 5.2.

| Opsi | ATE | Tracking dan inisialisasi | Penilaian |
|---|---|---|---|
| bbox | Jauh lebih buruk, atau tidak ada | Gagal mulai di 2 dari 3 sekuens | Jangan dipakai |
| mask | Tidak lebih baik dari OFF | Baik di TUM, hampir selalu gagal di `bonn_crowd2` | Lebih aman dari bbox |
| + `SkipDuringInit` | Tidak ada perbaikan yang terbukti | Semua run berhasil mulai. Di uji B, ter-track sama atau lebih tinggi dari OFF | Dipakai di campaign, tidak terbukti lebih baik dari OFF |
| + cek gerak | Tidak ada perbaikan yang terbukti | Di bawah filter biasa di ketiga sekuens | Tidak perlu dipindahkan ke repo ini |

**Soal ATE yang meledak (sampai 18-30 m).** Ini terjadi juga dengan filter OFF: 2 dari 5 run di `walking_xyz` uji B dan 1
dari 5 di `bonn_crowd2` uji A. Setelah skalanya dikoreksi, ATE run-run itu turun ke 0,08-0,22 m. Jadi
ledakannya berasal dari skala monokular, dan bukan cuma akibat filter. Bentuk trajektori run `walking_xyz` itu sendiri tetap
belum bagus (0,21-0,22 m). Pengecualiannya bbox, yang meleset di semua run `walking_xyz`.

## 7. Yang perlu ditanyakan ke dosen

1. **ATE tetap tanpa koreksi skala (`-a`), atau ditambah versi dengan koreksi skala (`-as`)?** Usulan: `-a` tetap metrik
   utama supaya sama dengan manuskrip, `-as` dilaporkan sebagai pendamping, plus ATE kamera diam sebagai pembanding.
2. **Apakah cukup filter biasa, tanpa cek gerak?** Di uji B cek gerak tidak memberi keuntungan.
3. **Apakah persentase ter-track dan jumlah run gagal boleh jadi metrik utama bersama ATE?** Tanpa itu, run yang cuma
   sempat ter-track sebentar kelihatan bagus.
4. **Filter tidak terbukti lebih baik dari OFF di campaign. Apakah boleh dilaporkan sebagai temuan?** ATE DynaSLAM
   monokular juga tidak membaik (bagian 2.3).
5. **Apakah fokus skripsi boleh digeser ke kuantisasi?** Usulan: INT8 menghemat waktu deteksi dan energi tanpa penurunan
   akurasi SLAM yang terdeteksi.
6. **Apakah ICL-NUIM di proposal masih wajib?** Setahu kami dataset itu statis dan tanpa orang, jadi tidak bisa menguji
   filter dinamis. Kalau tetap perlu, bisa dijalankan sebagai campaign terpisah.

## 8. Keterbatasan

- Campaign: filter OFF cuma diuji dengan FP16. Daya diukur per 1 detik, dan waktu deteksi dicatat dalam milidetik bulat.
- Uji A dan B cuma memakai 3 sekuens dan maksimal 5 run per mode.
- Uji B terhenti setelah 26 run dan dilanjutkan sekitar 13 jam kemudian. Semua run `bonn_crowd2` ada di bagian kedua, dan urutannya
  tetap selang-seling antar mode.
- Run bbox dan mask di uji A hampir identik satu sama lain (misalnya inisialisasinya selalu di frame yang sama), dan
  sebabnya belum diketahui. Variasi aslinya mungkin lebih besar, jadi p-value uji A jangan dipakai untuk klaim.
- 15 run mask + skip di uji A dijalankan setelah 45 run lainnya, tidak selang-seling.
- `bonn.yaml` memakai 1000 fitur ORB, sedangkan `TUM3.yaml` sekitar 3000. Ini mungkin ikut membuat Bonn lebih rapuh, tapi
  belum diuji.

## 9. Langkah berikutnya

1. Minta keputusan dosen untuk pertanyaan di bagian 7, terutama koreksi skala, fokus skripsi, dan ICL-NUIM.
2. Kalau ICL-NUIM tetap perlu: siapkan data, ground truth, dan YAML kamera, lalu jalankan dengan binary dan engine yang
   sama.
3. Kalau ATE dengan koreksi skala disetujui: hitung dari trajektori yang sudah tersimpan, tanpa menjalankan ulang.

## 10. Sumber data

| Isi | Lokasi |
|---|---|
| Uji A | `oa3-agent/oa3_region_check.yaml`, `oa3-agent/results_region_check/` (commit `461fd9d` + perubahan yang belum di-commit) |
| Uji B | `/home/itmcs/khansa/dynamic-filter-oaslam/oa3-agent/motion_check_pilot.yaml` dan `results_motion_check/` (commit `92a2e9f`) |
| Uji margin | `oa3-agent/oa3_dilation_check.yaml`, `oa3-agent/results_dilation_check/` |
| Campaign | `oa3-agent/oa3_precision_filter.yaml`, `oa3-agent/results_precision_filter/` (`OA3_summary.md`, `OA3_stats.md`) |
| Perubahan kode | `Doc/CHANGES_DYNAMIC_FILTERING.md` |

Folder hasil tidak ikut git, jadi cuma ada di Jetson.

## 11. Referensi

- [1] C. Yu, Z. Liu, X.-J. Liu, F. Xie, Y. Yang, Q. Wei, Q. Fei, "DS-SLAM: A Semantic Visual SLAM towards Dynamic
  Environments", IROS 2018. arXiv:1809.08379.
- [2] B. Bescos, J. M. Fácil, J. Civera, J. Neira, "DynaSLAM: Tracking, Mapping and Inpainting in Dynamic Scenes", IEEE
  Robotics and Automation Letters, 2018. arXiv:1806.05620.

Isi yang dikutip di sini dicek ke versi arXiv. Nama konferensi dan jurnalnya perlu dicek lagi sebelum masuk daftar pustaka.
