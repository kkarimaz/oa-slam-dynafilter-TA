# Catatan OA-3 — setup, perubahan, dan keputusan yang masih pending

Dibuat 2026-10-04 s/d 2026-10-08. Catatan ini didokumentasikan sesuai permintaan PANDUAN_ASISTEN.md
("Catat setiap keanehan... catatan ini ikut dikirim").

## 1. Setup awal: adaptasi `oa3_config.yaml` dari template Bu Ika ke environment lokal

`oa3_config.yaml` yang diterima masih berisi path milik komputer Bu Ika (`/home/ika/OA-SLAM-YOLOv8n`,
`/data/tum/...`) dan beberapa ketidakcocokan dengan fork `oa-slam-yolov8n-seg`. Perubahan yang dilakukan:

- `project.oa_slam_root`: `/home/ika/OA-SLAM-YOLOv8n` → `/home/khansa/Documents/coding/oa-slam-yolov8n-seg`
- `project.arg_template`: field `{show_viewer}` dibuang. Fork ini punya **7 argumen posisi saja**
  (`argc != 8` dicek strict di `Examples/oa-slam.cc`), tidak ada argumen `show_AR_viewer` terpisah.
  Template asli akan membuat SEMUA run gagal (usage-error) kalau tidak diubah.
- `project.ignore_file`: diisi `oa3-agent/config/ignore_none.txt` (file baru, kosong) — bukan `""` atau
  `"null"`. `preflight.py` mengecek strict bahwa file ini harus benar-benar ada di disk; isi kosong
  (0 kategori) secara fungsional setara dengan file yang tidak ada (fork ini toleran, tapi preflight-nya
  sendiri tidak).
- `project.reloc_mode`: `points` → `points+objects` — **ASUMSI, belum diverifikasi ke naskah** (lihat
  bagian 3, poin 2 di bawah). Nilai ini konsisten dengan seluruh pengujian OA-SLAM yang sudah dilakukan
  sebelumnya di repo ini, tapi bukan hasil pengecekan langsung ke teks manuskrip.
- `project.show_viewer`: dihapus (tidak dipakai lagi di template).
- `ablation.default`: ditambah `OASLAM_HEADLESS: 1` — bukan parameter asosiasi OA-SLAM, tapi env var
  yang dibaca `Examples/oa-slam.cc` untuk mematikan window Map/AR Viewer. Dicek ke `oa3/runner.py` dan
  `oa3/evaluate.py`: key ini tidak pernah muncul sebagai baris `EFFECTIVE k=v` (karena bukan salah satu
  dari 7 anchor `tools/patch_params.py`), jadi aman — tidak memicu `effective_mismatch` palsu.
- `datasets.*`: `seq_dir`/`frames_list`/`gt`/`yaml`/`det_json` untuk 4 sekuens (`fr3_walking_half`,
  `fr2_desk_w_person`, `bonn_person_track`, `bonn_crowd`) diganti ke path asli di
  `/media/khansa/KINGSTON/Dataset/...`. Kamera Bonn dipetakan ke `Cameras/TUM3.yaml` (tidak ada
  `bonn.yaml` di fork ini; Bonn RGBD Dynamic pakai sensor yang sama dengan TUM fr3, sudah dikonfirmasi
  di benchmark 60-run sebelumnya).

Detail lengkap nilai lama → baru ada di riwayat git/percakapan; `oa3_config.yaml` saat ini adalah
sumber kebenaran untuk apa yang benar-benar dipakai.

## 2. File baru yang dibuat

- `oa3-agent/detections/{fr3_walking_half,fr2_desk_w_person,bonn_person_track,bonn_crowd}_yolov8n.json`
  — di-generate dengan `scripts/generate_detections.py --weights yolov8n-seg.pt --conf 0.5 --imgsz 320
  --device cpu` (confidence sama dengan naskah). Total 6.642 frame diproses dari 4 sekuens.
- `oa3-agent/config/ignore_none.txt` — file kosong untuk argumen `categories_to_ignore_file`.
- `oa3-agent/catatan_oa3.md` — file ini.

## 3. Perbaikan pada tools milik agen (bukan fork OA-SLAM)

`tools/patch_params.py` versi asli gagal mendeteksi `Examples/oa-slam.cc` sebagai "file main" (lihat
`find_main_cc()`), karena fork ini menulis `vTimesTrack.push_back(ttrack);` sedangkan tool mencari
pola `vTimesTrack[ni] = ttrack;` (upstream OA-SLAM resize+index, fork ini reserve+push_back — hasil akhir
identik karena loop frame diproses berurutan tanpa skip, hanya beda idiom C++). Regex di `find_main_cc()`
diperluas untuk menerima kedua pola. Tanpa ini, 2 anchor (`main_include`, `log_frame`) permanen
"FILE MISSING" dan `--apply` menolak berjalan sama sekali (termasuk untuk 12 anchor lain yang sudah benar).

## 4. Patch pada fork OA-SLAM — DIMINTA PERSETUJUAN & DISETUJUI di sesi 2026-10-04

1. **Manual, sebelum `patch_params.py --apply`** — `Examples/oa-slam.cc`:
   - tambah `#include <cstdio>`
   - tambah `std::printf("FRAME %d %.3f\n", ni, ttrack * 1000.0); std::fflush(stdout);` tepat setelah
     `vTimesTrack.push_back(ttrack);` (instrumentasi latency per-frame yang dipakai `oa3.evaluate`)
2. **`tools/patch_params.py --apply`** (setelah `--diff` ditunjukkan dan disetujui):
   - `src/Tracking.cc`, `include/Tracking.h` dipatch untuk mengekspos 7 parameter asosiasi objek
     (`OA_DET_SCORE, OA_IOU2D, OA_IOU3D, OA_TIME_DIFF, OA_NB_MATCH, OA_MIN_OBS, OA_MAP_OBS`) sebagai env
     var, plus instrumentasi log `EFFECTIVE/ASSOC/LANDMARK_NEW/LOST/RELOC`.
   - File baru `include/oa3_params.h` dibuat (struct `oa3::Params`, defaults persis sama dengan sebelum
     patch — kalau env var tidak di-set, perilaku tidak berubah).
   - Backup otomatis `*.oa3.orig` dibuat untuk tiap file yang diubah (`--revert` tersedia).
3. **Rebuild**: `cd build && make clean && make -j4` — sukses, 0 error. (Sempat ada laporan error di sisi
   user saat rebuild pertama kali; `clean build` ulang di sesi asisten berhasil tanpa error — kemungkinan
   isu transient saat parallel build, tidak reproducible.)

Semua 17 anchor di `patch_params.py --check` sekarang `found` atau `already applied`. 7 default yang
terdeteksi dari source (`0.5, 0.2, 0.3, 30, 10, 10, 40`) cocok 100% dengan yang tertulis di
`ablation.default`.

## 5. Smoke test (`bonn_crowd`, cell `default` + `P1_tight`, run01) — 2026-10-04

- Status kedua run: `ok`, coverage 0.973 (di atas ambang 0.90).
- `EFFECTIVE` values echo persis sesuai yang diminta per cell (default: IOU2D=0.2/IOU3D=0.3;
  P1_tight: IOU2D=0.4/IOU3D=0.5) → exposure parameter terbukti bekerja, bukan sekadar ter-set tapi
  diabaikan kode.

### TEMUAN: control check GAGAL pada evaluasi pertama

`oa3.evaluate` melaporkan ATE (cell `default`) = **0.1109 m**, jauh dari rentang referensi campaign
5-run sebelumnya (0.06–0.07 m) — melebihi `control_tolerance_rel: 0.25` di config.

**Diagnosis** (dilakukan manual dengan `evo_ape` langsung ke trajectory yang sama,
`results_oa3/bonn_crowd/default/run01/camera_poses_*_tum.txt`, 928 baris, 25 di antaranya pose identity):

| Protokol | ATE RMSE |
|---|---|
| `-as` (Sim(3), koreksi skala), tanpa drop pose identity — protokol campaign sebelumnya | 0.0656 m ✅ cocok referensi |
| `-a` (SE(3), tanpa skala), pose identity di-drop dulu — protokol `oa3_config.yaml` saat ini | 0.1029 m |
| `-a` (SE(3), tanpa skala), TANPA drop pose identity | 0.1029 m (identik dengan baris di atas) |

Kesimpulan: **drop pose identity tidak berpengaruh sama sekali** (hasil identik sampai 6 desimal).
**Satu-satunya penyebab selisih adalah pilihan alignment SE(3) vs Sim(3).** Ini masuk akal secara teknis:
OA-SLAM berjalan monocular, skala absolut tidak teridentifikasi dari gambar saja, sehingga evaluasi
tanpa koreksi skala (SE(3)) akan menghukum selisih skala kecil sebagai error tambahan — padahal bentuk
trajectory-nya sama persis (dikonfirmasi: cell `P1_tight` yang IoU-nya beda jauh dari default,
ATE-nya malah LEBIH BAIK, 0.0988 m vs 0.1109 m — pola seperti ini wajar kalau sumber error dominannya
memang skala, bukan akurasi tracking).

## 6. Status keputusan per 2026-10-08 (lihat bagian 7–8 untuk detail/koreksi)

1. ~~Protokol alignment evaluasi~~ — **SELESAI**, lihat bagian 8: README sudah eksplisit menyatakan
   manuskrip memakai SE(3), config sudah benar, tidak perlu diubah.
2. **`project.reloc_mode: points+objects`** — **DIPUTUSKAN JALAN DENGAN ASUMSI, BELUM TERVERIFIKASI**.
   Ini satu-satunya item dari daftar asal yang benar-benar tidak terjawab di
   `README.md`/`PANDUAN_ASISTEN.md`/`SKILL.md` (cuma ditulis "sama dengan yang dipakai di naskah", tanpa
   nilai). User dikonfirmasi tidak punya akses ke naskah saat ini (2026-10-08) dan memilih lanjut jalan
   dengan `points+objects` (konsisten dengan seluruh pengujian project ini sejak awal). **PENTING:**
   ini harus di-cross-check ke naskah IJRA 21448 oleh Bu Ika sebelum hasil OA-3 dipakai di revisi —
   kalau ternyata beda, seluruh matrix (semua tahap) perlu dijalankan ulang karena `reloc_mode`
   mempengaruhi cara kerja relocalization yang dipakai di semua sel.
3. ~~Struktur matrix ablasi (OFAT vs sequential/greedy)~~ — **SELESAI**, lihat bagian 7: user eksplisit
   memilih sequential/greedy dan menyatakan sudah dikonfirmasi ke Bu Ika.

## 7. PERUBAHAN DESAIN: sequential/greedy menggantikan OFAT — 2026-10-08

Atas permintaan eksplisit user, desain matrix ablasi diubah dari **OFAT** (yang didokumentasikan di
`PANDUAN_ASISTEN.md`/`SKILL.md`, 6 sel × 4 sekuens × 3 ulangan = 72 run, tiap keluarga parameter diuji
independen relatif ke `default`) menjadi **sequential/greedy**: nilai IoU "terbaik" dari tahap P1 dibawa
tetap (fixed) ke pengujian P2, lalu nilai P1+P2 terbaik dibawa tetap ke pengujian P3.

**User menyatakan ini sudah dikonfirmasi ke Bu Ika Candradewi** (sesi tanya-jawab 2026-10-08). Asisten
sudah menyampaikan secara eksplisit bahwa kedua desain ini menjawab pertanyaan ilmiah yang berbeda
(OFAT = sensitivitas/robustness terhadap pilihan parameter, yang diminta Reviewer A/D; sequential/greedy
= pencarian kombinasi parameter optimal) sebelum user mengonfirmasi untuk lanjut dengan sequential.

Tahapan:
1. **Tahap P1**: sel `default`, `P1_loose`, `P1_tight` (IoU2D/IoU3D), semua parameter lain di default.
2. **Tahap P2**: sel baru yang menggabungkan IoU "terbaik" Tahap 1 dengan `OA_MIN_OBS` low/default/high.
3. **Tahap P3**: sel baru yang menggabungkan IoU terbaik + MIN_OBS terbaik, dengan person dipakai vs
   `drop_categories: [0]`.

**Kriteria "terbaik" (ditentukan asisten — TIDAK ADA di `PANDUAN_ASISTEN.md`/`SKILL.md`/`README.md`,
karena dokumen-dokumen itu didesain untuk OFAT yang tidak butuh kriteria "menang"):**
- Metrik: **ATE RMSE** (metrik utama yang sudah dipakai `oa3.evaluate`/`oa3.report` di seluruh pipeline
  ini, bukan metrik baru).
- Agregasi dalam 1 sel: **median** dari 3 ulangan per sekuens (median dipilih karena tahan terhadap
  1 run yang nge-fluke — lihat variasi run-to-run `fr1_desk2` di campaign 60-run sebelumnya).
- Agregasi antar sekuens: rata-rata dari median di atas, **hanya 3 sekuens dinamis**
  (`fr3_walking_half`, `fr2_desk_w_person`, `bonn_person_track`) — **`bonn_crowd` (kontrol) TIDAK
  dipakai untuk memilih "terbaik"**, tetap hanya untuk stability-check (±2%).
- Sel dengan skor rata-rata terendah = menang, nilai parameternya di-fix ke tahap berikutnya.

## 8. Koreksi: protokol alignment TERNYATA sudah terjawab di dokumen (bukan pending)

Sebelumnya (bagian 6 di atas) asisten salah mengira protokol alignment evaluasi (SE(3) vs Sim(3)) masih
perlu dikonfirmasi ke Bu Ika. Setelah dibaca ulang, `README.md` section 6 poin 2 sudah eksplisit:
"Naskah memakai Umeyama SE(3) (`evo_ape -a`)... paket ini mengikuti naskah (`align_scale: false`)."
Config `oa3_config.yaml` SUDAH BENAR (`align_scale: false`). ATE 0.1109 m pada smoke test `bonn_crowd`
cell `default` adalah **angka yang benar** di bawah protokol manuskrip, BUKAN kegagalan. Angka referensi
"0.06–0.07 m" di `SKILL.md`/`PANDUAN_ASISTEN.md` ditulis berdasarkan campaign 60-run sebelumnya yang
memakai Sim(3) (protokol berbeda) — referensi itu sendiri yang perlu diperbarui untuk pemakaian
selanjutnya, bukan hasil run OA-3 ini.

## 9. INSIDEN: proses `oa-slam` yang di-timeout runner jadi zombie, numpuk 14+ proses — 2026-10-08/09

Tahap 1 sequential dimulai 2026-10-08 21:21. Run pertama (`fr3_walking_half`, cell `default`, run01)
tidak kunjung selesai. Dicek ±9 jam kemudian (2026-10-09 06:30):

- Proses `oa-slam` (PID 19238) masih hidup, **CPU time 8:57:10**, state `R` (running), **hanya 1 thread**
  (normalnya belasan — Tracking/LocalMapping/LoopClosing/LocalObjectMapping/OpenCV worker pool — artinya
  macet SEBELUM `System` mulai spawn thread-thread itu).
- `run.log` berhenti tepat setelah baris startup (`C++ version: ...`), lalu ada baris
  `[oa3] TIMEOUT after 2400 s` — runner **sudah mendeteksi timeout 40 menit lalu**, tapi proses
  `oa-slam`-nya sendiri tidak pernah benar-benar mati.
- `pgrep -af "bin/oa-slam"` menemukan **14 proses oa-slam berjalan bersamaan** (`fr3_walking_half` run01-03
  x 3 cell, ditambah `bonn_person_track` run01-02 x 3 cell) — seluruh matrix berjalan maju terus walau
  tiap run sebelumnya tidak pernah benar-benar berhenti.
- `uptime`/`free -h` menunjukkan load average 14.49 dan **swap terpakai 96% (1.9/2.0 GB)** — sistem
  mengalami memory/swap thrashing parah, kemungkinan karena 14 proses mencoba memuat vocabulary
  `ORBvoc.txt` (139 MB) secara bersamaan.

**Root cause**: `oa3/runner.py` menjalankan setiap sel dengan
`subprocess.run(cmd, shell=True, ..., timeout=...)`. Dengan `shell=True`, child process langsung dari
Python adalah `/bin/sh -c <cmd>`, bukan `oa-slam` itu sendiri. Ketika timeout, Python hanya
mengirim sinyal ke `/bin/sh` tersebut — proses `oa-slam` yang sebenarnya (cucu, bukan anak langsung)
jadi **orphan** dan terus berjalan selamanya. Setiap run berikutnya yang juga timeout menambah satu
proses orphan lagi, mencetuskan efek bola salju (makin banyak proses orphan → makin berat beban
CPU/memori → run berikutnya makin lambat → makin besar kemungkinan ikut timeout juga).

**Tindakan yang diambil:**
1. Semua proses `oa-slam` orphan (14 proses) dan proses `oa3.runner` yang masih berjalan di-`kill -9`
   manual. Sistem kembali normal setelah itu (load average turun, RAM/swap kembali ke pemakaian wajar).
2. **`oa3/runner.py` diperbaiki**: subprocess sekarang dijalankan dengan
   `subprocess.Popen(..., start_new_session=True)` (menaruh shell + oa-slam dalam process group sendiri),
   dan saat `TimeoutExpired`, yang dibunuh adalah **seluruh process group**
   (`os.killpg(os.getpgid(proc.pid), signal.SIGKILL)`), bukan cuma proses shell wrapper-nya.
3. Fix divalidasi dengan `tests/run_mock_pipeline.sh --fast` — lolos bersih (resume/retry OK, semua 18
   run mock tereksekusi, laporan ter-generate).

**BELUM terjawab**: apakah `fr3_walking_half` memang punya bug/kondisi spesifik yang membuatnya macet di
tahap load (bukan cuma kebetulan unlucky), atau murni efek sistem yang sudah ter-overload dari run-run
SEBELUMNYA di urutan matrix (tapi run pertama ini adalah run PERTAMA yang dieksekusi, jadi seharusnya
tidak ada proses lain yang kompetisi resource saat itu dimulai — ini masih mengherankan). Rencana:
retry `fr3_walking_half` cell `default` run01 sendirian dengan timeout lebih singkat dulu (misal 300s)
untuk cepat ketahuan kalau macet lagi, baru diperpanjang kalau ternyata butuh waktu lama tapi progress
(bukan macet total).

## 10. HASIL Tahap 1 (P1) — selesai 2026-10-09 23:36

36 run (3 sel x 4 sekuens x 3 ulangan), hasil: `ok=25, low_coverage=9 (semua di bonn_person_track),
skipped(sudah ada)=2`.

**Anomali tercatat**: `fr3_walking_half` cell `P1_tight` run02 — ATE RMSE **36.3184 m** (jump=1,
RPE max=11.35), outlier ekstrem dibanding run lain di sel yang sama (0.57 m, 0.44 m) — kemungkinan
besar kehilangan tracking total akibat non-determinisme multi-threading (lihat diskusi sebelumnya
soal variasi run-to-run). Kriteria "terbaik" memakai **median** per sekuens (bukan mean) justru
dirancang untuk kasus seperti ini — outlier ini otomatis diabaikan dan tidak mendistorsi skor akhir.

**`bonn_person_track`**: SEMUA 9 run (3 sel x 3 ulangan) berstatus `low_coverage` (0.49–0.62, ambang
0.90). Pola merata di semua nilai P1 → kemungkinan karakteristik sekuens ini sendiri (scene dinamis
dengan orang yang di-track), bukan efek parameter P1. Tidak menghalangi pipeline (sesuai desain
`low_coverage` = "kept and flagged"), tapi perlu diperiksa di `OA3_report.md` section 3 nanti —
mungkin perlu didiskusikan dengan Bu Ika apakah hasil sekuens ini tetap dipakai untuk skor "terbaik"
mengingat baseline-nya sendiri sudah rendah.

**Skor "terbaik" (median ATE RMSE per sekuens, dirata-rata di 3 sekuens dinamis, `bonn_crowd`
dikecualikan — lihat kriteria bagian 7):**

| Sel | `fr3_walking_half` | `fr2_desk_w_person` | `bonn_person_track` | Skor rata-rata |
|---|---|---|---|---|
| `default` | 0.4362 | 1.3734 | 0.3541 | 0.7212 |
| `P1_loose` | 0.4329 | 0.7230 | 0.3564 | **0.5041** |
| `P1_tight` | 0.5739 | 1.0334 | 0.3412 | 0.6495 |

**PEMENANG TAHAP 1: `P1_loose` (OA_IOU2D=0.10, OA_IOU3D=0.15)**, dibawa fixed ke Tahap 2.

## 11. HASIL Tahap 2 (P2) — selesai 2026-10-10 01:37

24 run baru (2 sel baru x 4 sekuens x 3 ulangan). Hasil: `ok=17, low_coverage=7`.

**Anomali tercatat (2 outlier ekstrem baru, keduanya di `P1best_P2low`)**:
- `fr3_walking_half P1best_P2low run03`: ATE **11.48 m** (jump=1)
- `fr2_desk_w_person P1best_P2low run01`: ATE **68.58 m** (jump=1) — outlier terbesar sejauh ini
- `fr3_walking_half P1best_P2high run01`: coverage **3.6%** (hampir total gagal track) — ini run yang
  sama yang di-flag live waktu Stage 2 jalan; run02/run03 di sel yang sama normal (cov 0.95-0.99),
  jadi ini one-off fluke, bukan sel P1best_P2high yang secara sistematis buruk di sekuens ini.

Sekali lagi, kriteria median per sekuens berhasil meredam efek outlier-outlier ini ke skor akhir.

**Skor (median ATE RMSE per sekuens, rata-rata di 3 sekuens dinamis):**

| Sel | `fr3_walking_half` | `fr2_desk_w_person` | `bonn_person_track` | Skor rata-rata |
|---|---|---|---|---|
| `P1best_P2low` (MIN_OBS=5) | 0.4374 | 1.4062 | 0.3622 | 0.7353 |
| `P1best_P2default` (MIN_OBS=10, = `P1_loose` reuse) | 0.4329 | 0.7230 | 0.3564 | **0.5041** |
| `P1best_P2high` (MIN_OBS=20) | 0.4389 | 1.1485 | 0.3646 | 0.6507 |

**PEMENANG TAHAP 2: `P1best_P2default` (MIN_OBS=10, tetap di nilai default)** — menggeser MIN_OBS ke
arah manapun (5 atau 20) membuatnya lebih buruk. Baseline untuk Tahap 3: IOU2D=0.10, IOU3D=0.15,
MIN_OBS=10 (persis sama dengan cell `P1_loose` yang sudah ada).

## 12. HASIL Tahap 3 (P3) dan HASIL AKHIR sequential search — selesai 2026-10-10 09:44

12 run baru (1 sel baru x 4 sekuens x 3 ulangan). Hasil: `ok=9, low_coverage=3` (semua 3
`low_coverage` di `bonn_person_track`, konsisten dengan Tahap 1 & 2).

**Skor (median ATE RMSE per sekuens, rata-rata di 3 sekuens dinamis):**

| Sel | `fr3_walking_half` | `fr2_desk_w_person` | `bonn_person_track` | Skor rata-rata |
|---|---|---|---|---|
| `P1best_P2best_default` (person dipakai, = `P1_loose` reuse) | 0.4329 | 0.7230 | 0.3564 | **0.5041** |
| `P1best_P2best_noperson` (person dibuang) | 0.4450 | 1.2056 | 0.3766 | 0.6757 |

**PEMENANG TAHAP 3: `P1best_P2best_default`** — membuang person sebagai landmark justru memperburuk
skor (terutama di `fr2_desk_w_person`, 0.72→1.21).

### HASIL AKHIR SEQUENTIAL/GREEDY SEARCH (3 tahap)

**Kombinasi parameter terbaik yang ditemukan: `OA_IOU2D=0.10, OA_IOU3D=0.15, OA_MIN_OBS=10 (default),
person landmarks tetap dipakai.`**

Dengan kata lain: dari 3 keluarga parameter yang diuji (P1 asosiasi IoU, P2 observasi minimum,
P3 person landmarks), **hanya P1 yang memberikan perbaikan** dibanding nilai default manuskrip
(skor 0.5041 vs default murni P1/default/default = 0.7212 di Tahap 1) — menggeser P2 atau membuang
P3 dari nilai default-nya masing-masing justru memperburuk skor, bukan memperbaiki.

Total run di seluruh campaign sequential: 72 (36 Tahap 1 + 24 Tahap 2 + 12 Tahap 3). Skor "terbaik"
dihitung HANYA dari 3 sekuens dinamis (`fr3_walking_half`, `fr2_desk_w_person`, `bonn_person_track`);
`bonn_crowd` tetap dipakai sebagai stability-check (lihat bagian 13).

**Catatan interpretasi (bukan keputusan asisten — murni laporan skor dari skrip):** hasil ini TIDAK
sama dengan hasil OFAT yang didokumentasikan di `PANDUAN_ASISTEN.md` (lihat bagian 6-7) — sequential
search ini menjawab pertanyaan "kombinasi parameter apa yang paling akurat", BUKAN "apakah akurasi
sensitif terhadap pilihan parameter" yang diminta Reviewer A/D. Perbedaan desain ini perlu
dipertimbangkan Bu Ika saat menulis bagian respons ke reviewer.

## 13. PERINGATAN: `OA3_report.md` otomatis TIDAK cocok dengan desain sequential — baca sebelum dipakai

`python -m oa3.report --config oa3_config.yaml --zip` berhasil jalan (`oa3_handoff_20261010_0945.zip`,
38.4 MB, 72 run), tapi laporan yang di-generate (`results_oa3/OA3_report.md`) punya 2 masalah karena
`ablation.families` di config tidak pernah diupdate untuk struktur sequential (section 7 & 12 di atas):

1. **Section 2 "Completeness"** melaporkan "Missing runs" untuk `P2_low`, `P2_high`, `P3_noperson`
   (36 run) — ini BUKAN run yang gagal, ini cell OFAT asli yang memang sengaja tidak pernah dijalankan
   sebagai cell berdiri sendiri (diganti `P1best_P2low` dkk yang menggabungkan IoU P1 terbaik).
2. **PENTING — Section 4 & 7 memakai agregasi mean±SD, bukan median.** Ini membuat outlier ekstrem
   (ATE 36 m di `P1_tight`, 68 m di `P1best_P2low` — lihat bagian 10-11) TIDAK ter-filter, menghasilkan
   angka "Δ vs default" yang absurd: **"+2711.7%"** untuk `P1_tight` di `fr3_walking_half`, **"+892.3%"**
   untuk rata-rata `P1_tight` di draft paragraf manuskrip (section 7). **Angka-angka ini JANGAN dipakai
   di naskah** — gunakan angka median di bagian 10-12 di atas, yang memang dipilih justru untuk tahan
   terhadap outlier semacam ini.

**Yang BISA dipercaya dari handoff zip ini**: `oa3_results.csv` (data mentah 72 run, tidak diringkas,
aman dipakai untuk analisis ulang), seluruh folder `<sekuens>/<sel>/runNN/` (trajectory, keyframe, peta
objek, log — lengkap, tidak ada yang dipotong), `config_used.yaml`, `platform.json`.

**Rekomendasi**: kirim `catatan_oa3.md` ini bersama handoff zip ke Bu Ika — bagian 10-12 berisi hasil
sequential search yang sudah benar (median-based), dan bagian ini menjelaskan kenapa `OA3_report.md`
section 4/7 tidak boleh dikutip langsung.

## 14. Konfirmasi: semua output mentah per-run sudah tersimpan lengkap

Dicek langsung isi folder `results_oa3/bonn_crowd/default/run01/`: berisi
`camera_poses_*.txt/.json/_tum.txt`, `keyframes_poses_*.json/_tum.txt`, `map_objects_*.obj/.txt`,
`map_points_*.obj`, `map_*.mappoints/.keyframes/.features/.objecttracks/.yaml`, seluruh CSV timing,
`run.log`, `meta.json`, `eval.json`. Bukan cuma metrik ringkas — semua artefak mentah per run sudah
otomatis dipindahkan & disimpan oleh `oa3.runner` (tidak perlu perubahan lebih lanjut untuk ini).

## 15. Campaign kedua: deteksi real-time (CPU), bukan JSON precomputed — 2026-10-13

**Instruksi Bu Ika**: campaign OA-3 harus dijalankan dengan deteksi *real-time*, bukan dari file JSON
precomputed. Ini campaign terpisah dari bagian 1-14 di atas (yang semua pakai `det_json` = file JSON),
dijalankan di laptop/workstation (CPU) — sisi GPU/TensorRT di Jetson belum dikerjakan, menunggu
instruksi terpisah.

**Perubahan teknis** (lihat juga pesan commit terkait kalau sudah di-commit):
- `oa3_config.yaml`: `det_json` tiap dataset diarahkan ke `yolov8n-seg.onnx` (bukan file JSON lagi) —
  memicu jalur `ObjectDetector` (live inference, `src/ImageDetections.cc`) di `Examples/oa-slam.cc`,
  bukan `DetectionsFromFile`. Model, bobot, dan confidence (0.5) SAMA seperti sebelumnya — cuma sumber
  deteksinya yang berubah dari file ke live inference.
- Cell `P3_noperson` / `P1best_P2best_noperson`: filter person (COCO id 0) dipindah dari `drop_categories`
  (filter JSON, tidak bisa dipakai lagi tanpa JSON) ke `ignore_file` (`config/ignore_person.txt`, isi "0")
  — mekanisme fork-native yang juga dihormati `ObjectDetector::detect()`.
- `execution.results_root` diubah ke `results_oa3_realtime_cpu` (BUKAN menimpa `results_oa3/` yang lama)
  supaya tidak campur/tertukar dengan hasil campaign JSON di bagian 1-14.
- `CLAUDE.md` & `README.md` diupdate: aturan lama "no TensorRT" sudah usang untuk sisi deteksi
  real-time CPU ini (tetap belum ada TensorRT sama sekali di codebase untuk sisi Jetson/GPU).

**Hasil**: 108 run (4 sekuens x 9 cell x 3 ulangan) selesai — `ok=79, low_coverage=29`.
- 27 dari 29 `low_coverage` ada di `bonn_person_track` (SEMUA 9 cell x 3 ulangan) — **pola identik**
  dengan yang sudah terdokumentasi di bagian 1-14 untuk campaign JSON (coverage 0.49-0.62 di situ juga).
  Bukan regresi baru dari real-time, karakteristik sekuens itu sendiri.
- 1 outlier di `fr3_walking_half/P1best_P2high` dan 1 di `fr2_desk_w_person/P1best_P2best_noperson` —
  juga konsisten dengan pola non-determinism run-to-run yang sudah pernah dilihat sebelumnya.

**TEMUAN BARU — control-check flag beda dari campaign JSON**: `bonn_crowd` (kontrol) bergerak **-25.2%**
di cell `P2_high` (OA_MIN_OBS=20), melebihi `control_tolerance_rel: 0.25`. Di campaign JSON lama, cell
yang flag justru `P1best_P2best_noperson` (+30%), BUKAN `P2_high`. Data mentah (median ATE per run,
`oa3_results.csv`):

| run | `default` ATE median | `P2_high` ATE median |
|---|---|---|
| 1 | 0.0886 | 0.0701 |
| 2 | 0.0893 | 0.0660 |
| 3 | 0.1140 | 0.0692 |

Spread rapat per grup (tidak overlap), tidak ada `jump`/`RELOC` anomali pembeda — kemungkinan ini efek
nyata dari `OA_MIN_OBS=20`, bukan noise. **Belum diputuskan asisten** — ini perlu dibawa ke Bu Ika:
apakah `bonn_crowd` masih valid dipakai sebagai kontrol parameter-insensitive, atau temuan ini perlu
dicatat di manuscript.

**PERINGATAN yang SAMA seperti bagian 13 berlaku lagi di sini**: `results_oa3_realtime_cpu/OA3_report.md`
section 4 pakai agregasi mean±SD (bukan median) dan `ablation.families` di config cuma mencakup cell
OFAT asli (P1_loose/P1_tight, P2_low/P2_high, P3_noperson) — BUKAN cell sequential (`P1best_P2low`, dst).
Jadi section 4/7 report otomatis **tidak** menjawab "kombinasi mana yang menang di bawah deteksi
real-time" — itu perlu dianalisis manual dari `oa3_results.csv` (median per sel, seperti bagian 10-12),
BELUM dikerjakan asisten untuk campaign real-time ini. Kalau Bu Ika/user perlu angka "pemenang
sequential" versi real-time, ini pekerjaan tambahan yang belum dilakukan.

**Rekomendasi handoff**: kirim `catatan_oa3.md` (file ini) bersama
`results_oa3_realtime_cpu/oa3_handoff_20261013_1536.zip` ke Bu Ika — zip-nya sendiri sudah lengkap
(`config_used.yaml`, `platform.json`, `OA3_report.md`, 3 figure, `oa3_results.csv`, seluruh raw
per-run `run.log`/`meta.json`/`eval.json`/trajectory), tapi interpretasinya butuh catatan di bagian
ini (terutama soal control-check `P2_high` dan limitasi section 4/7 report).

## 16. Campaign ketiga: deteksi real-time GPU (TensorRT) di Jetson — 2026-10-13/14

**Tujuan**: matrix 108 run yang SAMA PERSIS dengan campaign CPU di bagian 15 (9 cell x 4 sekuens x 3
ulangan, parameter sama, model/bobot/conf 0.5/ORB/kamera sama). Satu-satunya yang beda adalah backend
inference (TensorRT di GPU, bukan OpenCV DNN di CPU). Tujuannya membandingkan akurasi **dan** komputasi.
Dikerjakan di branch `jetson` (bukan `main`).

**Platform**: Jetson AGX Xavier, L4T R35.5 / JetPack 5.1.3, aarch64, 8 core, 30 GB RAM. CUDA 11.4,
cuDNN 8.6, TensorRT 8.5.2.2, OpenCV 4.10 (CUDA build di /usr/local), Python 3.8.10.
`nvpmodel` = **MAXN**. **`jetson_clocks` TIDAK aktif** (butuh sudo, mesin dipakai bersama), jadi
frekuensi CPU/GPU masih diatur DVFS. Ini kondisi pengukuran yang perlu disebut di naskah. Saat campaign
berjalan tidak ada job berat dari user lain (baseline RAM sebelum mulai 5.26 GB).

### Perubahan yang dibuat (branch `jetson`, satu commit per concern, tanpa co-author)

1. `c5ce3e5` merge `origin/main` ke `jetson` (bagian 15 + config real-time CPU). Konflik hanya di
   `det_json`, yang di-resolve ke path Jetson. `osmap.pb.*` versi Jetson (protoc 3.6.1) TIDAK ditimpa.
2. `8354d38` config: `ignore_file` cell `P3_noperson` / `P1best_P2best_noperson` diarahkan ke path repo
   Jetson. Path laptop dari merge tidak ada di Jetson.
3. `6a8a751` **detector baru `TRTDetector`** (`include/TRTDetector.h`, `src/TRTDetector.cc`) yang
   memakai API TensorRT 8.5 asli (`deserializeCudaEngine`, `enqueueV2`, buffer `cudaMalloc`, satu CUDA
   stream). Binding diidentifikasi berdasarkan **peran** (input / output 3-D deteksi / output 4-D
   proto), bukan indeks, karena urutan engine (`images`, `output1` protos, `output0` deteksi) berbeda
   dari ONNX. Post-processing (transpose, skor + `ignored_cats_`, NMS 0.5/0.45, mask sigmoid + crop)
   **disalin verbatim** dari `ObjectDetector::detect()`. `ObjectDetector` sendiri tidak diubah,
   sehingga campaign CPU tetap reproducible. CMake: TensorRT opsional (`find_library(nvinfer)`, define
   `USE_TENSORRT`); build tanpa TensorRT tetap jalan, hanya tidak punya jalur `.engine`.
4. `7f806b7` `Examples/oa-slam.cc`: argumen deteksi berekstensi `.engine` → `TRTDetector`.
5. `4ddbe39` `.gitignore`: `*.engine`. Engine terikat ke versi TRT/GPU, jadi tidak di-commit.
6. `7c6eb5b` `oa3_config.yaml`: keempat `det_json` → `yolov8n-seg.engine`;
   `results_root: results_oa3_realtime_gpu`.

**Engine** `yolov8n-seg.engine` (root repo, untracked): TRT 8.5.2 plan, **FP32**, input 1x3x320x320
(sama dengan ONNX). Dicek dengan satu frame: output identik dengan `yolov8n-seg.onnx` sampai selisih
relatif ~3e-6, jadi model/bobotnya sama dan hanya backend yang berbeda. md5: onnx
`6832bc4b1b512af13e9bf40d34c563c3`, engine `a5d0ccdf9e031e66a78dee67d737240a`. **Belum dicek**: apakah
md5 ONNX di laptop sama (kalau beda, campaign CPU dan GPU memakai bobot berbeda).

### Smoke test

Manual, `bonn_crowd` default, mesin yang SAMA (Jetson), engine vs ONNX lewat OpenCV DNN CPU:

| | TensorRT (`.engine`) | OpenCV DNN CPU (`.onnx`) |
|---|---|---|
| detection_ms mean (median) | 24.0 (24) | 82.0 (81) |
| FRAME ms mean (median), end-to-end | 84.5 (83.3) | 137.9 (136.9) |
| frame ter-track | 903/928 | 903/928 |
| ATE median / RMSE (m) | 0.081 / 0.089 | 0.086 / 0.105 |

Forward pass murni TRT ~5 ms. Sisa ~19 ms dari 24 ms adalah pre/post-processing di CPU (blobFromImage,
loop skor 2100 kandidat, decode mask ke resolusi penuh), yang identik dengan versi CPU.

Smoke harness (`bonn_crowd` default + `P1_tight` run01): keduanya `ok`, coverage 0.973,
`effective_mismatch {}`. Kedua run ini dipakai ulang oleh runner (`skipped (done)=2`). git_head-nya sama
(`7c6eb5b`) dengan 106 run lainnya, jadi semua 108 `meta.json` mencatat commit yang sama.

### Hasil campaign (22:58 → 04:53, ~5 j 55 m)

`python -m oa3.runner` → `ok=76, low_coverage=30, skipped(done)=2`, **0 failed, 0 timeout**. Evaluate:
108/108 terevaluasi, `ok=78, low_coverage=30`, **effective_mismatch `{}` di semua 108 run**. Report
§3: control `bonn_crowd` **stabil**. Tidak ada cell yang melewati ±25 %; terbesar `P2_low` −23.1 % dan
`P1best_P2low` −20.6 %. Flag `P2_high` −25.2 % di campaign CPU (bagian 15) **tidak** muncul di GPU
(+2.1 %).

- `low_coverage`: 27 dari 30 di `bonn_person_track` (semua cell x ulangan), pola sama persis dengan
  campaign JSON dan CPU. Sisanya 3 run: `fr3_walking_half default run02` (0.88),
  `fr2_desk_w_person P2_high run02` (0.42), `fr2_desk_w_person P1best_P2low run01` (0.84).
- **Outlier ekstrem (ATE RMSE > 3 m, semua jump=1)**: 8 run. `fr3_walking_half`: default r3
  (10.99), P3_noperson r3 (48.5), P1best_P2high r1 (41.6) **dan r2 (59.7)**, P1best_P2best_noperson r1
  (48.7). `fr2_desk_w_person`: P2_low r2 (52.2), P3_noperson r2 (206.3), P1best_P2low r1 (176.7).
  Jumlahnya lebih banyak dari campaign CPU (bagian 15: 2 outlier). Pada `fr3_walking_half
  P1best_P2high`, 2 dari 3 run meledak, sehingga **median sel itu sendiri ikut rusak (41.57 m)**.
  Kriteria median tidak bisa melindungi kasus ini.

**Sequential/greedy, kriteria yang sama dengan bagian 10-12** (median ATE RMSE per sekuens dari 3
ulangan, dirata-rata di 3 sekuens dinamis, `bonn_crowd` dikecualikan):

| Tahap | Sel | fr3_walking_half | fr2_desk_w_person | bonn_person_track | Skor |
|---|---|---|---|---|---|
| 1 | `default` | 1.5870 | 0.9706 | 0.3664 | 0.9747 |
| 1 | `P1_loose` (0.10/0.15) | 0.4430 | 1.3971 | 0.3685 | 0.7362 |
| 1 | `P1_tight` (0.40/0.50) | 0.4453 | 1.3030 | 0.3783 | **0.7089** |
| 2 | `P1best_P2low` (MIN_OBS=5) | 0.4319 | 0.4877 | 0.3628 | **0.4275** |
| 2 | `P1_loose` (MIN_OBS=10) | 0.4430 | 1.3971 | 0.3685 | 0.7362 |
| 2 | `P1best_P2high` (MIN_OBS=20) | 41.5748 | 1.3316 | 0.3807 | 14.4290 |
| 3 | `P1_loose` (person dipakai) | 0.4430 | 1.3971 | 0.3685 | 0.7362 |
| 3 | `P1best_P2best_noperson` | 0.4683 | 1.0843 | 0.3626 | **0.6384** |
| ref | `P2_low` (OFAT) | 0.4378 | 1.4177 | 0.3724 | 0.7426 |
| ref | `P2_high` (OFAT) | 0.4420 | 0.3446 | 0.3888 | 0.3918 |
| ref | `P3_noperson` (OFAT) | 0.5431 | 0.4487 | 0.3586 | 0.4501 |

**Interpretasi (laporan skor, bukan keputusan asisten):**
- Cell sequential di config (`P1best_*`) **di-hardcode dari pemenang campaign JSON** (P1_loose,
  MIN_OBS=10). Di GPU pemenang tahap 1 justru `P1_tight`, tetapi selisihnya tipis (0.709 vs 0.736).
  Akibatnya tahap 2-3 di GPU **tidak** mengikuti pemenangnya sendiri: tahap 2 dikondisikan pada
  P1_loose, dan tahap 3 dikondisikan pada MIN_OBS=10, padahal pemenang tahap 2 di GPU adalah MIN_OBS=5.
  Greedy yang konsisten untuk GPU butuh cell tambahan (mis. `P1tight_P2low/high`), dan itu **belum
  dijalankan**.
- Skor didominasi `fr2_desk_w_person`, yang spread antar-run-nya besar (dalam satu sel bisa 0.25 sampai
  1.6 m, ditambah outlier ratusan meter). Dengan n=3, hampir semua perbedaan antar sel masih di dalam
  variasi run-to-run. Report §4 juga mencatat "ranges separated" hanya di 1 kasus (`P2_high` di fr2).
  Jadi kesimpulannya lebih aman ditulis sebagai "akurasi tidak sensitif secara konsisten terhadap
  parameter ini", bukan "kombinasi X menang".
- Peringatan bagian 13 tetap berlaku: `OA3_report.md` §4/§7 memakai mean±SD (mis. "+1547.2 %" untuk
  `P2_low` di fr2), jadi **jangan dikutip**. Gunakan tabel median di atas atau `oa3_results.csv`.

### Komputasi (GPU, dari skrip/log, 108 run)

| sekuens | track_ms mean / median (end-to-end per frame) | ≈ FPS | detection_ms mean / median / p95 |
|---|---|---|---|
| fr3_walking_half | 94.3 / 92.9 | 10.8 | 23.6 / 23.3 / 25.3 |
| fr2_desk_w_person | 125.2 / 122.7 | 8.2 | 23.2 / 23.0 / 24.8 |
| bonn_person_track | 78.2 / 77.3 | 12.9 | 23.0 / 22.0 / 25.3 |
| bonn_crowd | 76.4 / 76.4 | 13.1 | 23.6 / 22.8 / 25.3 |
| **semua** | 93.5 (mean) / 82.2 (median) | | 23.3 (mean) / 23.0 (median of medians) |

`track_ms` = t1→t2 di `Examples/oa-slam.cc`: load gambar + CLAHE/blur + deteksi + `TrackMonocular`.
`detection_ms` = `detection_ms.csv` per run, yang **tidak** diagregasi `oa3.evaluate`; dihitung manual.
Waktu deteksi stabil (~23 ms) di semua sekuens. Perbedaan `track_ms` antar sekuens datang dari bagian
SLAM (ORB + objek), bukan dari detektor.

tegrastats (1 Hz, hanya selama window run; power rail tidak terbaca tanpa sudo): CPU rata-rata 23 %
(8 core, maks 71 %), GPU (GR3D) rata-rata 15 % (bursty, puncak 99 % per deteksi), RAM sistem 5.6-6.5 GB
(baseline idle 5.26 GB termasuk user lain), suhu GPU maks 42 °C, CPU maks 44 °C. **Tidak ada thermal
throttling.**

**Perbandingan CPU vs GPU**: angka campaign CPU (`results_oa3_realtime_cpu`, laptop) **tidak ada di
Jetson**, jadi perbandingan lintas-mesin belum dihitung. Perbandingan yang sudah bisa dibuat, di
hardware yang sama (Jetson, smoke `bonn_crowd`): deteksi 82 → 24 ms (**3.4x**), frame end-to-end
138 → 84.5 ms (**1.6x**, ~7.3 → ~11.8 FPS). Perlu diingat: perbandingan laptop-CPU vs Jetson-GPU
mencampur dua variabel (hardware dan backend). Kalau tujuannya mengisolasi efek backend, perbandingan
yang bersih adalah Jetson-ONNX vs Jetson-TRT. Untuk itu matrix penuh Jetson-ONNX bisa dijalankan kalau
dibutuhkan (~1.6x lebih lama dari campaign GPU).

### Artefak

`results_oa3_realtime_gpu/oa3_handoff_20261014_0500.zip` (59.6 MB). Isinya `config_used.yaml`,
`platform.json`, `OA3_report.md`, 3 figure, `oa3_results.csv`, raw per-run lengkap, ditambah
`tegrastats_realtime_gpu.log` dan `runner_realtime_gpu.out` (dua log ini ditambahkan manual ke zip).

### Rekomendasi handoff

1. Cek `md5sum yolov8n-seg.onnx` di laptop = `6832bc4b...`.
2. Di laptop: hitung tabel median yang sama untuk `results_oa3_realtime_cpu/oa3_results.csv`, lalu
   bandingkan `track_ms` dan `detection_ms` CPU vs GPU. Tetap perhatikan catatan hardware-vs-backend
   di atas.
3. Bawa ke Bu Ika: (a) pemenang tahap 1 berbeda antar campaign (JSON: loose, GPU: tight, selisih
   tipis), sehingga sequential berbasis cell hardcode tidak konsisten antar backend; (b) outlier GPU
   lebih banyak (8 vs 2), dan satu sel kehilangan median-nya; (c) flag control `P2_high` dari campaign
   CPU tidak muncul di GPU.
4. `reloc_mode: points+objects` masih belum diverifikasi terhadap naskah.
5. Branch `jetson` belum di-push.

## 17. Repeated run 5x, 12 sekuens, TensorRT (BUKAN ablation) — 2026-10-14

**Permintaan Bu Ika**: setiap sekuens dalam daftar 12 sekuens di-rerun 5x di Jetson dengan TensorRT.
Ini campaign terpisah dari ablation (bagian 16): **hanya parameter default manuskrip** (DET_SCORE
0.5, IOU2D 0.2, IOU3D 0.3, TIME_DIFF 30, NB_MATCH 10, MIN_OBS 10, MAP_OBS 40, person tetap dipakai,
`reloc_mode points+objects`), tanpa cell ablation.

**Perubahan**: config baru `oa3_repeat5_gpu.yaml` (commit `d690d50`), diturunkan dari
`oa3_config.yaml`. Yang beda hanya `datasets` (12 sekuens), `runs_per_cell: 5`, `cells: {}`,
`families: {}`, `control_sequence: null`, dan `results_root: results_repeat5_gpu`. Engine, binary dan
evaluasi sama dengan bagian 16 (ATE RMSE dengan SE(3) Umeyama tanpa skala, frame untracked dibuang).
Kamera: fr1 → `TUM1.yaml`, fr2 → `TUM2.yaml`, fr3 dan Bonn → `TUM3.yaml`. Pemetaan nama:
`rgbd_bonn_person_track` = folder `rgbd_bonn_person_tracking` (yang pertama, bukan `..._tracking2`).
`fr3_sitting_xyz`, `fr1_desk2`, `fr1_room` dan `fr2_pioneer_slam` diberi `set: static` (label saja,
tidak mempengaruhi eval). Semua 60 `meta.json` mencatat git_head `d690d50`.

**Jalan**: 20:31 → 22:59 (~2 j 28 m). Hasil 60/60, **0 failed**, `ok=30, low_coverage=30`,
`effective_mismatch {}` di semua run. Control check report §3 "not evaluated" karena memang tidak ada
cell selain default (bukan error).

| sekuens | ok/5 | coverage median | ATE RMSE median | mean ± SD | min–max | RPE median | jump (run) | track_ms median | ≈FPS | det ms |
|---|---|---|---|---|---|---|---|---|---|---|
| fr3_sitting_xyz | 5 | 0.96 | 0.305 | 0.294 ± 0.022 | 0.258–0.311 | 0.008 | 0 | 101.5 | 9.8 | 24.9 |
| fr3_walking_half | 5 | 0.98 | 0.464 | 4.535 ± 6.047 | 0.392–13.860 | 0.220 | 5 | 92.4 | 10.8 | 23.8 |
| fr3_walking_xyz | 4 | 0.93 | 0.276 | 1.179 ± 2.033 | 0.254–4.816 | 0.133 | 4 | 87.0 | 11.5 | 24.3 |
| fr2_desk_w_person | 5 | 0.97 | 0.875 | 0.999 ± 0.285 | 0.703–1.325 | 0.008 | 1 | 126.8 | 7.9 | 23.3 |
| fr3_walking_static | 3 | 0.93 | 0.103 | 0.205 ± 0.286 | 0.025–0.713 | 0.012 | 1 | 75.2 | 13.3 | 24.4 |
| fr3_walking_rpy | 1 | 0.84 | 0.166 | 0.164 ± 0.020 | 0.130–0.181 | 0.040 | 5 | 80.3 | 12.5 | 23.5 |
| bonn_crowd | 5 | 0.97 | 0.102 | 0.104 ± 0.015 | 0.092–0.128 | 0.009 | 0 | 77.8 | 12.9 | 23.6 |
| bonn_person_track | 0 | 0.48 | 0.393 | 0.386 ± 0.019 | 0.353–0.402 | 0.291 | 5 | 78.7 | 12.7 | 22.9 |
| bonn_crowd2 | 2 | 0.83 | 0.141 | 0.220 ± 0.178 | 0.093–0.522 | 0.052 | 3 | 69.1 | 14.5 | 23.3 |
| fr1_desk2 | 0 | 0.82 | 0.549 | 0.939 ± 0.779 | 0.470–2.306 | 0.142 | 5 | 81.7 | 12.2 | 22.9 |
| fr1_room | 0 | 0.35 | 0.504 | 0.423 ± 0.186 | 0.144–0.622 | 0.080 | 5 | 78.7 | 12.7 | 22.3 |
| fr2_pioneer_slam | 0 | 0.49 | 1.563 | 1.463 ± 0.267 | 1.030–1.732 | 0.309 | 5 | 83.4 | 12.0 | 21.3 |

(ATE/RPE dalam meter; "jump (run)" = jumlah run dari 5 yang punya ≥1 lompatan RPE > 0.5 m; track_ms
= end-to-end per frame termasuk deteksi; det ms = rata-rata `detection_ms.csv`.)

**Catatan penting untuk interpretasi:**
- **ATE pada sekuens low_coverage tidak sebanding dengan sekuens lain.** Evaluasi membuang frame
  untracked, sehingga ATE `fr1_room` (coverage 0.26–0.53), `fr2_pioneer_slam` (0.34–0.80) dan
  `bonn_person_track` (0.38–0.62) hanya mengukur bagian lintasan yang berhasil di-track. ATE yang
  kecil di sana tidak berarti sistemnya bagus. Kalau dilaporkan, tulis bersama coverage-nya.
- Outlier (ATE > 2 m): `fr3_walking_half` run03 (13.86) dan run04 (7.51), `fr3_walking_xyz` run05
  (4.82), `fr1_desk2` run01 (2.31). Karena itu mean±SD di sekuens ini menyesatkan; **pakai median**.
  Untuk sekuens tanpa outlier, spread 5 run cukup rapat (mis. `bonn_crowd` 0.092–0.128,
  `fr3_sitting_xyz` 0.258–0.311).
- `fr3_walking_half` dan `fr2_desk_w_person` juga ada di campaign ablation (cell `default`, 3 run,
  bagian 16). Median ablation 1.587 / 0.971 vs 5x di sini 0.464 / 0.875. Selisihnya besar di
  walking_half karena median 3 run ikut rusak oleh outlier, jadi 5 run memang lebih stabil.
- Waktu deteksi stabil (21–25 ms) di semua sekuens. Variasi `track_ms` (69–127 ms) berasal dari bagian
  SLAM; `fr2_desk_w_person` paling lambat.
- `OA3_report.md` §4/§7 kosong/tidak relevan (tidak ada family ablation). Gunakan tabel di atas atau
  `oa3_results.csv` dan `oa3_cell_summary.csv`.

**tegrastats** (1 Hz, seluruh durasi): CPU rata-rata 20.8 % (maks 92 %), GPU rata-rata 16 % (puncak
99 %), RAM sistem rata-rata 5.8 GB (maks 6.3 GB), suhu GPU maks 42 °C, CPU maks 45 °C. Tidak ada
throttling. `jetson_clocks` masih OFF, MAXN.

**Artefak**: `results_repeat5_gpu/oa3_handoff_20261014_2304.zip` (24 MB). Isinya `oa3_results.csv`,
raw per-run lengkap, `config_used.yaml`, `platform.json`, report/figure, ditambah
`tegrastats_repeat5_gpu.log` dan `runner_repeat5_gpu.out`.

## 18. Koreksi dari Bu Ika (2026-10-17) dan persiapan campaign FP16/640 — 2026-10-20

**Status: kode dan config siap, BELUM ada campaign yang dijalankan ulang** (sesuai instruksi user).
Campaign FP32/320 di bagian 16 (ablation) dan 17 (repeat 5x) **digantikan** oleh campaign baru ini
dan tidak boleh dipakai untuk naskah.

### Kesalahan pada campaign 16-17 yang dikoreksi

| # | Masalah | Fakta yang dicek |
|---|---|---|
| 1 | Engine FP32, seharusnya FP16 | `yolov8n-seg.engine` = FP32 |
| 2 | Input detektor 320, seharusnya 640 | ONNX/engine lama 1x3x320x320 |
| 3 | Bonn memakai `TUM3.yaml` | Komentar config lama ("intrinsik Bonn = TUM fr3") tidak pernah diverifikasi dan ternyata salah: Bonn fx 542.82 vs TUM3 535.4, dan Bonn punya distorsi. fr1/fr2/fr3 sudah benar. |
| 4 | GPU usage tidak ada di computation cost | Hanya ada 1 log tegrastats per campaign tanpa sudo: tidak ada rail daya dan tidak ada angka per run |
| 5 | Frame LOST masih punya pose | `TrackMonocular` mengembalikan `mTcw` di semua state. Dihitung ulang (indeks `LOST <n>` di log ternyata **1-based**; hitungan awal 572 frame yang aku laporkan ke user memakai 0-based dan **salah**): **635 frame LOST** tetap punya pose (488 frame di 42/60 run repeat5, 147 frame di 73/108 run ablation). Efeknya coverage dan ATE terhitung dengan pose yang tidak valid. |
| 6 | `jetson_clocks` mati | MAXN aktif, jetson_clocks off |
| 7 | Retry tidak sesuai protokol | Runner lama: exit code + timeout 2400 s + retry 1x |

### Perubahan (branch `jetson`, satu commit per concern, tanpa co-author)

1. **Engine FP16/640.** `yolov8n-seg.pt` di-export ulang ke `yolov8n-seg-640.onnx` (imgsz 640, opset 9,
   simplify, static batch 1 — sama dengan setting export model 320), lalu
   `trtexec --onnx=yolov8n-seg-640.onnx --saveEngine=yolov8n-seg-640-fp16.engine --fp16 --workspace=2048`
   di Xavier ini (TensorRT 8.5.2, JetPack 5.1.3). Log build: `engine_build/trtexec_640_fp16.log`
   (PASSED). Binding: images 1x3x640x640, output1 1x32x160x160, output0 1x116x8400, semua I/O FP32,
   sehingga `TRTDetector` tidak perlu diubah. md5: onnx `58273ffe505c45b86f28fcc7e5879ff5`, engine
   `0577258384b33e47e01fab4a7929fb39`. File model tetap di-gitignore. Model 320 lama tidak dihapus.
   - **Cek kesesuaian FP16 vs ONNX FP32** (onnxruntime CPU), 7 frame asli Bonn crowd + fr3 walking_xyz,
     preprocessing sama dengan C++: error relatif maksimum 0.7–1.9 % (wajar untuk FP16). Jumlah kandidat
     dengan skor > 0.5 **identik** di semua frame, kelasnya identik, selisih skor maksimum 0.013.
     Kandidat dengan skor yang sangat dekat 0.5 bisa saja berbalik di frame lain.
   - Throughput trtexec 113 qps (GPU compute median 7.5 ms). Angka ini diukur saat mesin tidak idle
     (tes mock berjalan), jadi hanya indikatif.
2. **`Cameras/bonn.yaml`**, dikonversi dari `~/Riset_SLAM/YDM-SLAM/Examples/RGB-D/bonn.yaml` (identik
   dengan versi ORB_SLAM3/YOSO/Panoptic) ke format kunci fork ini (`Camera.fx`, ...). Isinya fx
   542.822841, fy 542.576870, cx 315.593520, cy 237.756098, k1 0.039903, k2 −0.099343, p1 −0.000730,
   p2 −0.000144. Parameter ORB ikut file itu (keputusan user: "ORB ngikut yaml sequence-nya"), jadi
   **nFeatures 1000** untuk Bonn, sedangkan TUM1/2/3 di fork ini 2757/2900/3000. Diverifikasi:
   oa-slam mencetak fx 542.823, k1 0.039903, "Number of Features: 1000".
3. **`Examples/oa-slam.cc`** (rebuild): pose hanya disimpan bila `GetTrackingState() == OK`; state lain
   (LOST, NOT_INITIALIZED, ...) ditulis identitas. File baru per run `frame_states_<out>.csv`
   (frame, timestamp, state). Cek di 1 run `bonn_person_track` (scratchpad, bukan campaign):
   580/580 frame, 96 frame LOST, **0 frame non-OK yang punya pose**, dan 96 indeks LOST di log cocok
   semua dengan state 3 pada offset +1.
4. **Runner: protokol run tidak lengkap** (`oa3/runner.py`).
   - Lengkap = jumlah baris `FRAME` == frame di rgb.txt **dan** baris trajektori == frame. Exit code
     dicatat tetapi bukan penentu. Aturan ini dicek ke 168 run lama: semuanya lengkap, jadi tidak
     ada false-positive.
   - Run tidak lengkap dipindah ke `_incomplete/<seq>/<cell>/runNN__attemptK__<waktu>`, dicatat di
     `INCOMPLETE_ATTEMPTS.tsv`, lalu slot yang sama langsung diulang sampai lengkap. Folder run yang
     tertinggal dari sesi yang terputus dideteksi saat resume ("interrupted (found at resume)").
   - Hang: `run.log` tidak bertambah 300 s, atau run lebih dari 3600 s → process group di-kill → diulang.
   - Pengaman (runner berhenti dengan exit 3): satu slot 5x tidak lengkap, atau lebih dari max(2, 10 %)
     slot butuh diulang. Runner juga menolak start kalau masih ada proses `oa-slam` lain yang jalan.
   - Run lengkap **tidak pernah** diulang, apa pun ATE/coverage-nya. `meta.json` mencatat
     `attempt`/`retried`/`complete`/`frames_done`/`end_reason` + epoch start/finish.
   - Dites dengan mock: crash 1x, hang 1x (watchdog), pengaman 5 percobaan, pengaman jumlah slot,
     runner di-kill lalu resume. Semua sesuai harapan. `tests/run_mock_pipeline.sh` lulus.
5. **GPU usage per run** (`oa3/tegra.py`, `oa3/evaluate.py`): log tegrastats sepanjang campaign
   dipotong per jendela run. Kolom baru di `oa3_results.csv`: `gpu_util_mean/max`, `cpu_util_mean/max`,
   `emc_util_mean`, `ram_used_mb_max`, `gpu/cpu_temp_max`, `power_<RAIL>_mw_mean`,
   `energy_<RAIL>_j`, `tegra_samples`. Kolom lain: `attempt`, `retried`, `n_state_ok/lost/not_init`.
   Tanpa sudo, kolom power kosong.
6. **Statistik** (`oa3/stats.py`, **uji utamanya masih PROVISIONAL**): Holm untuk setiap famili.
   - Uji sensitivitas memberi run dari slot yang pernah diulang peringkat terburuk.
   - Efek diklaim hanya bila uji utama dan uji sensitivitas sama-sama p_Holm < 0.05.
   - Default `stratified_rank`: van Elteren/permutasi yang distratifikasi per sekuens. Pilihan lain
     `mannwhitney` per sekuens.
   - Perbandingan: setiap cell vs default, ditambah 3 kombinasi gate longgar vs `P1_loose`.
   - Dicek: p 1 strata = Mann-Whitney exact scipy; Holm cocok dengan hitungan tangan.
7. **Config baru**: `oa3_config_fp16.yaml` (ablation, 9 cell tetap, 3 run/cell →
   `results_oa3_realtime_gpu_fp16`, 108 run) dan `oa3_repeat5_gpu_fp16.yaml` (12 sekuens x default x 5 →
   `results_repeat5_gpu_fp16`, 60 run). Preflight OK. Config FP32 lama tidak diubah (arsip).
   Tidak ada greedy: nama cell `P1best_*` dipertahankan supaya folder sebanding, tetapi artinya
   sekarang "gate longgar 0.10/0.15", sebagai cell tetap.

### Cara menjalankan nanti (user, karena butuh sudo)

Urutan (repeat 5x dulu, lalu ablation; satu campaign saja pada satu waktu):
```
! sudo jetson_clocks                       # sekali per boot, sebelum campaign pertama
! nvpmodel -q                              # harus MAXN
! sudo nohup tegrastats --interval 1000 --logfile /home/itmcs/khansa/oa-slam-yolov8n-seg/oa3-agent/results_repeat5_gpu_fp16/tegrastats.log > /dev/null 2>&1 &
cd oa3-agent && nohup python3 -m oa3.runner --config oa3_repeat5_gpu_fp16.yaml > runner_repeat5_gpu_fp16.out 2>&1 &
# setelah selesai: python3 -m oa3.evaluate ...; lalu stop tegrastats:  ! sudo pkill tegrastats
```
Untuk ablation, ganti path log ke `results_oa3_realtime_gpu_fp16/tegrastats.log` dan config ke
`oa3_config_fp16.yaml`. `jetson_clocks` berlaku untuk seluruh mesin, termasuk user lain, dan reset setelah reboot.

### Masih terbuka / perlu keputusan

- **Uji statistik utama + jumlah run ablation.** Dengan 3 run/cell, Mann-Whitney per sekuens tidak
  pernah bisa p < 0.05 (p minimum 0.10). Dengan 5 run p minimum 0.0079, masih di atas ambang Holm
  0.05/32 = 0.0016. Uji yang distratifikasi per sekuens (satu p per cell) bisa mencapai p minimum
  1.25e-5 dengan 3 run. Jumlah run ablation tetap 3 ("disamakan"), kecuali diputuskan lain.
- Campaign CPU (laptop) masih ONNX 320 + Bonn TUM3. Akan disesuaikan sendiri oleh user.
- nFeatures Bonn 1000 vs TUM ~3000 (mengikuti file bonn.yaml). Ini perlu disebut kalau hasil Bonn
  dibandingkan dengan TUM.
- `reloc_mode: points+objects` masih belum diverifikasi terhadap naskah.
- Bug kecil di script contoh Bu Ika `~/Riset_SLAM/run_slam_repeat_benchmark_ORB_SLAM3.sh`:
  `fr3_walking_rpy` diarahkan ke folder `walking_static`, dan entri fr3 memakai `::` sehingga nama
  folder output jadi `:fr3_...`. Script itu tidak dipakai di sini, hanya dilaporkan.
