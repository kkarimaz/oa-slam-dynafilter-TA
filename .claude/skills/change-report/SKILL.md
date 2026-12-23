---
name: change-report
description: Write the detailed report of everything changed, added or removed in the repo. Use at the end of an implementation phase or whenever Khansa asks for a report of changes.
---

# Change report

Base the report on facts: `git diff --stat <base>..HEAD`, `git status`, and the actual file contents. Do not describe changes from memory.
`<base>` is the commit or branch Khansa started from (ask if unknown).

Write it to `Doc/CHANGES_DYNAMIC_FILTERING.md` (update, do not duplicate sections) and give a summary in chat in casual Bahasa Indonesia.

## Structure
1. **Ringkasan** – 5 to 10 lines: what the system can do now that it could not before.
2. **File yang diubah / ditambah / dihapus** – table: path | status (M/A/D) | what changed | why.
3. **Perubahan per modul** – for each touched class/function (Tracking, ORBextractor, LocalMapping, ObjectTrack/MapObject, Optimizer, Viewer, detector wrapper, ...): before vs after behaviour, with file:line references.
4. **Parameter config baru** – every new YAML key, its default, its effect.
5. **Keputusan desain** – choices made and alternatives rejected, with the reason (useful for the thesis Chapter III/IV).
6. **Cara build & menjalankan** – exact commands for baseline, dynamic filtering, and each TensorRT precision (monocular `bin/oa-slam` with 7 arguments and the oa3-agent configs, see CLAUDE.md).
7. **Hasil uji** – what was actually run and the numbers, or clearly "belum diuji" if not run.
8. **Keterbatasan & risiko** – known limitations, things that could break, deviations from the handover document / `Doc/DYNAMIC_FILTERING_PORTING.md`.
9. **TODO / yang perlu Khansa lakukan** – manual steps (e.g. building engines on the Jetson).
