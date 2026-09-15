# Reference material for the FB2027 DC submissions

Week 1, item 2 — "source any past DC EDR from FSG etc." There are no public FSG
EDRs/TVSDs from other teams (they are confidential to the team and judges, A5.2.1). What
*is* public are the teams' technical papers, which are what a strong ASF/TVSD reads like
anyway. Ranked by usefulness to us.

| File | What it is | Why it matters to us |
|---|---|---|
| `FB2027_Rules_V1.2.pdf` | **The rulebook**, 148 pp, 28.06.2026. `rules.txt` is the extracted text; `T14_*.txt`, `T15_*.txt`, `IN6_*.txt`, `D*_*.txt`, `A*_*.txt` are the DC sections pulled out. | Primary source for `01_DC_rulebook_notes.md`. |
| `AMZ_Driverless_Full_System_2019.pdf` | AMZ (ETH Zürich), *The Full Autonomous Racing System*, arXiv 1905.05150, 40 pp. Won FSG 2017/2018, FSI 2018. | The reference architecture our stack follows: exploration lap with SLAM → frozen map → localisation + MPC. Section structure is a good template for the ASF. Rahul's 4-page summary is `~/Downloads/AMZ_DRIVERLESS_REPORT.pdf`. |
| `IITB_Racing_Driverless_Stack_2024.pdf` | IIT Bombay Racing, arXiv 2408.06113, 8 pp. | **Indian team, same constraints as ours** (budget, sensor availability, Formula Student-AI). Closest peer. |
| `BME_FRED-003C_Stack_2025.pdf` | BME Formula Racing (Budapest), arXiv 2504.18439, 7 pp. | Their path from software stack to full-scale autonomous car — the integration story we are about to live. |
| `Stability_Aware_Velocity_Planning_2026.pdf` | arXiv 2606.10733, 7 pp. | Directly relevant to our grip-limited speed profile and the load-transfer gap. |
| `FMEA_Template.xlsx` | FB2027 FMEA template (Google Sheet export). | Required submission; the ASB/EBS rows are the ASR's. |

## Still to fetch (login-walled Google Docs — use the team's registered account)
From <https://formulabharat.com/formula-bharat-2027/resources/>:
- **Template_FB2027 – ASRQ** — your qualification form
- **FB2027_ASES_Template_V1-1** — Autonomous System Electrical Safety (EV+DC)
- **RES Guidelines_V1-0.pdf** — the RES spec T14.3.1 points to
- **FB2027 File Formatting Protocol_V1.1** — naming/format rules behind the A5.3.3 penalties
- ESF-1, ESF-2, ESOQ, SES, SE3D, IAD, BPEFS templates (EV side)
- **ASF template** and **ED rubric** — not on the page yet; check weekly

## Not public / do not chase
Other teams' actual TVSD/ASF/EDR submissions. Ask alumni networks or teams directly;
IITB Racing and Formula Manipal are the obvious Indian contacts.
