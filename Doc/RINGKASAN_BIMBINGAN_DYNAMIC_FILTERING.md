# Ringkasan untuk bimbingan: dynamic filtering di OA-SLAM

Per 24 Desember 2026. Semua angka dari Jetson AGX Xavier, YOLOv8n-seg TensorRT FP16 input 640, SLAM monokular.
Ini uji kecil untuk memilih setting, **bukan hasil akhir skripsi**. Campaign penuh belum dijalankan.

## 1. Kesimpulan

1. **Filter dinamis belum terbukti memperbaiki ATE dibanding OA-SLAM asli (filter OFF).** Tidak ada selisih ATE
   yang signifikan di uji A (60 run) maupun uji B (45 run).
2. **Membuang seluruh bbox orang merusak SLAM.** Di 2 dari 3 sekuens SLAM tidak pernah mulai (0 dari 5 run). Di sekuens
   ketiga ATE-nya 2,4-4,6 m. Kalau memfilter, pakai mask segmentasi.
3. **`SkipDuringInit` memperbaiki inisialisasi, bukan ATE.** Di `bonn_crowd2`, run yang berhasil mulai naik dari 2/5 ke
   5/5, tapi tracking-nya masih sering hilang.
4. **Cek gerak tidak lebih baik dari filter biasa.** Persentase ter-track-nya lebih rendah dari filter biasa di ketiga
   sekuens, dan ATE-nya tidak berbeda signifikan. Usulan: pakai filter biasa (mask + `SkipDuringInit`).
5. **ATE kita banyak dipengaruhi skala, bukan cuma bentuk trajektori.** Di `walking_xyz`, ATE 0,27-0,30 m hampir sama
   dengan ATE kamera yang dianggap diam (bagian 3.2). Cara pelaporannya perlu diputuskan sebelum campaign (bagian 7).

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

## 6. Ringkasan efek tiap opsi

| Opsi | ATE | Tracking dan inisialisasi | Penilaian |
|---|---|---|---|
| bbox | Jauh lebih buruk, atau tidak ada | Gagal mulai di 2 dari 3 sekuens | Jangan dipakai |
| mask | Tidak lebih baik dari OFF | Baik di TUM, hampir selalu gagal di `bonn_crowd2` | Lebih aman dari bbox |
| + `SkipDuringInit` | Tidak ada perbaikan yang terbukti | Semua run berhasil mulai. Di uji B, ter-track sama atau lebih tinggi dari OFF | **Usulan untuk campaign** |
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
4. **Kalau ATE filter akhirnya tidak lebih baik dari OFF, apakah boleh dilaporkan sebagai temuan?** DynaSLAM monokular
   juga begitu (bagian 2.3).
5. **Perbandingan CPU / FP32 / FP16 / INT8:** apakah CPU yang dimaksud CPU Jetson, dan apakah harus diuji dengan filter ON?

## 8. Keterbatasan

- Baru 3 sekuens, dan maksimal 5 run per mode.
- Uji B terhenti setelah 26 run dan dilanjutkan sekitar 13 jam kemudian. Semua run `bonn_crowd2` ada di bagian kedua, dan urutannya
  tetap selang-seling antar mode.
- Run bbox dan mask di uji A hampir identik satu sama lain (misalnya inisialisasinya selalu di frame yang sama), dan
  sebabnya belum diketahui. Variasi aslinya mungkin lebih besar, jadi p-value uji A jangan dipakai untuk klaim.
- 15 run mask + skip di uji A dijalankan setelah 45 run lainnya, tidak selang-seling.
- `bonn.yaml` memakai 1000 fitur ORB, sedangkan `TUM3.yaml` sekitar 3000. Ini mungkin ikut membuat Bonn lebih rapuh, tapi
  belum diuji.

## 9. Langkah berikutnya

1. Tetapkan jumlah run di campaign. Usulan: 10 run untuk sekuens Bonn, 5 run untuk TUM, karena variasi di
   `bonn_crowd2` terlalu besar untuk 5 run. Margin mask tetap 10 px.
2. Tetapkan mode filter. Usulan: mask + `SkipDuringInit`, tanpa cek gerak.
3. Jalankan campaign: 12 sekuens x 5 run untuk CPU, FP32, FP16, dan INT8 dengan filter ON, plus FP16 dengan filter OFF
   (300 run). Config-nya sudah ada, tapi mode filternya masih harus diganti dari bbox.

## 10. Sumber data

| Isi | Lokasi |
|---|---|
| Uji A | `oa3-agent/oa3_region_check.yaml`, `oa3-agent/results_region_check/` (commit `461fd9d` + perubahan yang belum di-commit) |
| Uji B | `/home/itmcs/khansa/dynamic-filter-oaslam/oa3-agent/motion_check_pilot.yaml` dan `results_motion_check/` (commit `92a2e9f`) |
| Perubahan kode | `Doc/CHANGES_DYNAMIC_FILTERING.md` |

Folder hasil tidak ikut git, jadi cuma ada di Jetson.

## 11. Referensi

- [1] C. Yu, Z. Liu, X.-J. Liu, F. Xie, Y. Yang, Q. Wei, Q. Fei, "DS-SLAM: A Semantic Visual SLAM towards Dynamic
  Environments", IROS 2018. arXiv:1809.08379.
- [2] B. Bescos, J. M. Fácil, J. Civera, J. Neira, "DynaSLAM: Tracking, Mapping and Inpainting in Dynamic Scenes", IEEE
  Robotics and Automation Letters, 2018. arXiv:1806.05620.

Isi yang dikutip di sini dicek ke versi arXiv. Nama konferensi dan jurnalnya perlu dicek lagi sebelum masuk daftar pustaka.
