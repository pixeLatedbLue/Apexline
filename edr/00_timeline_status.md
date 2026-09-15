# ASR 4-week timeline — status as of 2026-09-12

| Wk | Item | Status | Where |
|---|---|---|---|
| 1.1 | Note every detail about DC EDR from RB | **Done** | `01_DC_rulebook_notes.md` — with the correction that the EDR no longer exists; it is TVSD + ASF + ASRQ |
| 1.2 | Source past DC EDRs from FSG etc. | **Done, with a caveat** | `refs/README.md` + 4 papers. No team's actual EDR/TVSD is public (A5.2.1); the technical papers are the closest thing and are what an ASF should read like |
| 1.3 | Exact hardware parts list for the final car | **Done** | `02_hardware_parts_list.md` — 28 items, each with the rule that mandates it and have/choose/buy/build status |
| 2.1 | Fix the Gazebo sim (path fine in RViz, wrong in Gazebo) | **Done earlier** | Work Log phase 02: two plugins fighting the same joints, chassis 180° backwards, locked-spool differential (gain 0.75 → 0.97–1.01). Trackdrive DOO 8, 1.25 % off-course |
| 2.2 | Finalised architecture diagram, entire pipeline | **Done** | `03_architecture.md` — software pipeline, vehicle/safety chain, AS state machine |
| 3.1 | Document what is built and what has to be built | **Done earlier** | Capability Index (built), Scrutineering (to build), `HANDOFF.md` |
| 3.2 | Reasoning for decisions in all sections | **Done earlier** | Scrutineering findings + `HANDOFF.md` §4 "do not fix these" + §5 |
| 4.1 | Buffer | — | used |
| 4.2 | Start on the less-proven parts | **In progress** | Scrutineering "order of work": map-relative localisation, obstacle path, load transfer, nose-box/lidar via TF, end-to-end mission test |

## What only you can do (needs the team's FB portal login)
1. Pull the **deadlines** for TVSD / ASF / ASRQ / FMEA / ESF into `00_deadlines.md`.
2. Download the login-walled templates: **ASRQ, ASES, RES Guidelines, File Formatting Protocol**. Save PDFs in `refs/`.
3. Watch for the **ASF template** and **ED rubric** — neither is published yet.
4. Get your **transcript with course list** for the ASRQ (A4.9.3).
5. Decide whether to register a **second ASR** (with one ASR, that person may not drive — A4.9.3).

## What the software side still owes the ASF
- The three missions T14.10.1 requires that the sim does not implement: **EBS Test, Inspection, Manual Driving**.
- Verified **5 s in AS Ready** before Go and **3 s in AS Driving** before motion (T14.8.4–5) — `sim_signals` has `go_delay`; confirm the values.
- Brake-pressure feedback on CAN so the AS can satisfy T14.4.1 before closing the SDC.
