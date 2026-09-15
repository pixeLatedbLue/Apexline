# Formula Bharat 2027 — Driverless Cup: every rule that touches the ASR

Source: **FB2027 Rules V1.2 (28.06.2026)**, "Adaptation of FS-Rules 2026 v1.1", 148 pp.
Local copy: `edr/refs/FB2027_Rules_V1.2.pdf`. Rule numbers below are FB's; they match
FSG numbering for T11/T14/T15, so `ARCHITECTURE.md` already cites the right sections.

Compiled 2026-09-12. Week 1, item 1.

---

## 0. THE THING TO KNOW FIRST: there is no EDR

The changelog entry **S3.2 — "Replaced EDR and DSS with new TVSD"** is not a rename.
The Engineering Design Report and Design Spec Sheet no longer exist as deliverables.
What a DC team submits for the design event is:

| Document | What it is | Rule | Penalty if late |
|---|---|---|---|
| **TVSD** — Technical Vehicle System Documentation | Structured overview of the *whole vehicle* and design approach, judged against a rubric published on the website. Feeds Engineering Design (150 pts). | S3.2 | −10 pts/24 h from ED; after 7 days: de-registered from ED, 0 pts |
| **ASF** — Autonomous System Form | "Clearly structured documentation of the entire AS, including ASB." **This is the DC design document.** Template on the website. | T14.11.1, A5.1.1 | −10 pts/24 h overall; after 7 days: DR from Inspection + Dynamics |
| **ASRQ** — ASR Qualification | *Your* qualification: official university transcript showing CS/EE/mechatronics/robotics-type courses. | A4.9.3, A5.1.1 | −10 pts/24 h overall; after 7 days: DR from Inspection + Dynamics |

So the timeline's "make the EDR" is really: **write the ASF** (AS-specific, your document)
and **contribute the AS sections of the TVSD** (whole-vehicle, team document).
The ASRQ is a form you fill about yourself, plus a transcript.

**Not yet public:** the ED rubric (S3.5.4), the TVSD page limit, the ASF template
contents, the data-logger spec (T14.2.1), the RES spec (T14.3.1), and the cone/track
figures (D2.4.1) are all "will be published on the competition website". Check
<https://formulabharat.com/formula-bharat-2027/resources/> weekly. The ASRQ, ASES,
RES-Guidelines and File-Formatting docs listed there are login-walled Google Docs —
open them with the team's registered account and save PDFs into `edr/refs/`.

---

## 1. Who you are: the ASR (A4.9)

| Rule | Requirement |
|---|---|
| A4.9.1 | ≥1 ASR per team; responsible for **all** autonomous operations — work on the AS, racing, testing. |
| A4.9.2 | For an EV, the ASR must fulfil A4.3 and **replaces the ESO**. Extra ESOs may be registered for accumulator inspection / TS work only. ASRs + ESOs ≤ 4 people. |
| A4.9.3 | The ASR is the **only** person who may declare the AS safe for manual or autonomous operation. |
| A4.9.3 (dup.) | If only one ASR is named, **that ASR must not be a driver.** |
| A4.9.3 (dup.) | ASRQ: a bachelor's in CS / EE / mechatronics / automation / robotics or comparable study progress. Certificate must be an official university document listing completed courses. |
| A4.9.4 | Must be a valid team member with student status (A4.2.6). |
| A4.9.5 | Must accompany the vehicle whenever it is operated or moved on site. |
| A6.7.4 | The detachable ASMS handle/key must be… (removed for pushing — see rule text). |
| D2.5.4 | Only the ASR may switch the ASMS on at the start line, after an official approves. |
| D2.7.1 | After a run, the ASR deactivates the vehicle via the RES. |
| D2.7.2 | The ASR + one team member collect the vehicle immediately after approval. |
| T14.5.7 | The ASR ensures the ASMS is **locked out** (LOTO) whenever the car is outside the dynamic area or in manual mode. |

**Practical consequence:** the ASR is on their feet next to the car for every run of every
event. Plan the team so the ASR is not also the software lead debugging at a laptop.
Register a second ASR if at all possible (then the first may drive).

---

## 2. Every document a DC (EV+DC) team submits (A5.1.1)

All: IAD, SES, SE3D, BPPV, BPEFS, **TVSD**, CRD (BOM, CEXP, CSUP), PS, VSV, TMI
EV: ASES, FMEA, ESOQ, SVCR, ESF-1, ESF-2
DC: **ASRQ, ASF**

The ASR owns ASRQ and ASF outright, and the AS sections of TVSD, FMEA, ESF and VSV.

### Penalties (A5.3)
- Late: **10 pts per 24 h** (5 pts/24 h for late *corrections* after the 168 h grace).
- Non-submission after 7 days: **de-registration** from Inspection + Dynamics (ASF, ASRQ) or from ED with 0 pts (TVSD).
- Corrections must be uploaded within **168 h** of a reviewer notice.
- Wrong file type −5; wrong file name −2; **wrong template = treated as not submitted**; exceeding page/slide limit −2 (a non-required cover page counts); missing header/footer info 0–5.
- Consistent neglect of requested changes: flat −20 first time, more each repeat.
- Final revisions must be in **≥2 weeks before** the last approval date (A5.3.4).
- Forged data (wrong datasheet values, wrong images) = de-registration (A5.2.5).
- Missed ED session with <24 h notice: −50. Missed ED prelims slot booking: DR from ED.

---

## 3. Engineering Design event for DC (S3)

- ED is **150 pts** for DC (S3.6.1) out of a **600-pt** DC total (Table 3).
- Two rounds, prelims + finals, both on site (S3.1.3). **Separate DC finals** (S3.3.8).
- **No extra ED presentation for DC**, but scoring is adapted and **more judges focus on the AS** in the normal presentation (S3.3.7).
- Judges evaluate "TVSD responses to questions and an inspection of the vehicle" (S3.5.1). Points deducted if the team cannot explain the engineering (S3.5.3).
- **Vehicle must be finished, fully assembled, ready-to-race** at ED or the team gets **0 for the whole event** (S3.4.1–2). May be presented before passing tech inspection (S3.4.3).
- Anything referenced in the TVSD must be available at the event on request (S3.2.5).

### TVSD content (S3.2)
- Structured overview of the vehicle and design approach; enough detail to evaluate **design decisions, engineering methods, validation procedures** per the rubric (S3.2.1).
- **Three technical drawings — front, top, side — no renderings — each with overall length, width, height annotated at least once** (S3.2.3).
- Used to sort teams into ED queues (S3.2.4).

---

## 4. DC scoring (Table 3, D9.2)

| Event | Max pts | Formula |
|---|---|---|
| Engineering Design | 150 | rubric |
| DV Skidpad | 75 | D9.1.1 default; DC Tmax = **1.7·Tmin** (Table 7) |
| DV Acceleration | 75 | D9.1.1 default; Tmax = 1.7·Tmin |
| DV Autocross | 100 | `0.9·Pmax·((Tmax−Tteam)/(Tmax−Tmin)) + …`; **Tmax = time at 6 m/s**; Tteam = min(run1, avg(run1, run2)) |
| **Trackdrive** | **200** | `0.75·Pmax·(Tmax/Tteam − 1)`; **Tmax = 2× fastest**; + **2.5 % of Pmax per completed lap** (D9.2.4) |
| **Total** | **600** | no BPP, no Cost, no Endurance/Efficiency for DC |

**Where the points are:** Trackdrive is a third of the whole cup, and 2.5 %/lap means
**finishing 10 laps is worth 50 pts before any time score.** A slow, clean Trackdrive
beats a fast DNF. This is the strongest argument for the conservative mapping-lap
strategy and for DOO minimisation over lap time.

### DQ conditions during autonomous running (D2.6)
- Standstill >30 s without restarting → DQ (D2.6.1).
- Trackdrive: avg speed of first 3 laps <**2.5 m/s**, or any later lap <**3.5 m/s** → DQ (D2.6.2).
- RES signal loss provably not the team's fault → re-run possible, but **data logger data must be uploaded before notifying officials** (D2.6.3).

### Start procedure (D2.5)
- **No laptop, no jack, no pressure tank** at the start line (D2.5.1). The car must self-start.
- Must reach **"AS Ready" within 1 min** of staging or be sent back, priority lost (D2.5.2).
- Staged with **steering straight** (D2.5.3).

### Run pattern
- 4 runs each for Acceleration, Autocross, Skidpad (D1.3 table).
- Skidpad first-lap Tmax 1.7·Tmin, second 2.25·Tmin (Table 7, two DC Skidpad rows).

---

## 5. Autonomous System technical rules (T14) — the compliance checklist

| # | Rule | Requirement | Our status |
|---|---|---|---|
| 1 | T14.2 | **Data logger** (official unit, team installs). Team provides a *basic* signal set and a *vehicle-individual* set monitored by the ASB. Spec "on the website". | not started — spec not published |
| 2 | T14.3 | **RES** — purchased standard unit, remote + vehicle module. E-stop opens SDC; **"Go" starts the pre-selected mission.** Relay hard-wired in series in the SDC (T14.3.4); **bypassed by a NC relay in manual mode**, that relay supplied directly by the ASMS with a safety-certified forcibly-guided/mirrored NO contact in series with the ASMS (T14.3.5). Antenna unobstructed (T14.3.6). | `sim_signals` models Go; hardware not integrated |
| 3 | T14.4 | SDC may only be closed by the AS if: *manual* → manual mission selected and ASB verified deactivated; *autonomous* → mission selected, ASMS on, **brake pressure built up**. | `control_node` / `can_adapter` logic; needs brake pressure feedback on CAN |
| 4 | T14.5 | **ASMS**: per T11.2, in a **blue circle ≥50 mm** on high-contrast background, marked **"AS"**. Switches power to **all steering and brake actuators** together with LVMS (a relay is allowed). ASMS off ⇒ no AS actuation, sensors may stay on, car pushable, car drivable manually. ASMS on ⇒ nobody in the car, no manual steps except TS activation. **LOTO capability required.** | hardware |
| 5 | T14.6 | Steering actuation **only in R2D or AS Emergency**. Manual steering possible **without release steps** when ASMS off. | actuator design constraint |
| 6 | T14.7 | Actuator decoupling allowed only if it cannot block manual operation. Sensor repositioning to fixed positions allowed. No parts removed except covers; fasteners loosened not undone; locked in all positions. | mount design |
| 7 | T14.8 | AS states per **Figure 15** flowchart: AS Off / Ready / Driving / Emergency / Finished. R2D only via RES "Go" after **≥5 s in AS Ready** (T14.8.4). **No motion until ≥3 s in AS Driving** (T14.8.5). EBS "activated" = supply path cut after checkup (T14.8.1). | `sim_signals` has go_delay; verify 5 s + 3 s |
| 8 | T14.9 | **Three ASSIs**: AS Off = off; Ready = **yellow continuous**; Driving = **yellow flashing**; Emergency = **blue flashing**; Finished = **blue continuous**. Flash 2–5 Hz, 50 % duty. One each side behind cockpit (160 mm below main-hoop top, 600 mm above ground), one rear on centreline (160 mm below hoop top, 100 mm above brake light). Entire surface of ≥1 ASSI visible from any angle at 1.6 m height within 3 m. Per T11.10. **Buzzer** in AS Emergency: 1–5 Hz, 50 %, **80–90 dBA at 2 m, 8–10 s.** | `control_gui` shows ASSI logic; hardware |
| 9 | T14.10 | Missions: **Acceleration, Skidpad, Autocross, Trackdrive** (DC), plus **EBS Test, Inspection, Manual Driving**. **Inspection mission** = slowly spin drivetrain + sine-wave steering, jacked up, wheels off, 25–30 s then AS Finished. Mission selectable **without an external device**; shown on an **AMI** readable beside the ASMS. | 4 DC missions done in sim; **EBS Test, Inspection, Manual missing**; AMI hardware |
| 10 | T14.11 | **ASF** submission. | not started |

---

## 6. Autonomous System Brake / EBS (T15) — the safety-critical part

| Rule | Requirement |
|---|---|
| T15.1.1 | ASB with EBS mandatory for autonomous mode. |
| T15.1.2 | All ASB parts inside the rollover envelope, except brake system (T6) and deactivation points. |
| T15.1.4 | **Manual braking always possible; highest of manual/autonomous pressure wins.** |
| T15.1.5 | Master cylinders not in series. |
| T15.1.7–8 | **Two deactivation points**: no electrical power needed, near each other, within surface envelope, near ASMS *or* on top between front bulkhead and front hoop near centreline, protected from cone strikes, ≤2 push/pull/turn actions with order shown, marked **"Brake release"**, **red handle**. |
| T15.2.1 | **EBS passive, mechanical energy storage only.** Power loss ⇒ immediate emergency brake at T15.4 performance. |
| T15.2.2 | EBS supplied by LVMS + ASMS + the NO contact of the T14.3.5 relay + an SDC-supplied relay (parallel to AIRs, **not delayed**). |
| T15.3.1–2 | **Initial self-check** (can it operate, can it build pressure) then **continuous monitoring** of ASB + its SCS. |
| T15.3.3 | That safety logic on **one single PCB** (sensor routing may use others). **Not on the Jetson.** |
| T15.3.4–5 | Auto-transition to **safe state** (standstill, brakes engaged, SDC open) if T15.2.1 can't be ensured or a single additional failure would lose all braking. |
| T15.4.1 | **Reaction time ≤200 ms** from SDC opening to deceleration start. |
| T15.4.2 | **Average decel >10 m/s²** dry. |
| T15.4.3 | Single failure ⇒ still ≥ half of that. |
| T15.4.4 | Stable while decelerating. |

`ARCHITECTURE.md` Layer 3 already reflects this. The actuator plant's APPS/BSE
interlock is a *software* model; the T15.3.3 PCB is separate hardware still to be built.

---

## 7. AS Inspection — what to bring (IN6.1.1)

- Data sheets for **all** perception sensors
- **Proof that all perception sensors meet local legislation** — for a lidar this means the laser-class (Class 1 eye-safety) certificate. Easy to forget, hard to get on the day.
- RES remote control
- ASF (printed)
- Tools for (dis)assembly of AS parts
- Print-outs of rule questions, if any were asked

IN1.2.2 [DC ONLY]: must pass **all** parts of tech inspection including the AS parts.
The EBS brake test is referenced at IN11.2 (T15.3.6).

---

## 8. Other DC-tagged rules

- **A1.2.6–9, A1.3**: DC definition and eligibility (see `refs/A1_dc_definition.txt`).
- **A5.6.2–5**: VSV (Vehicle Status Video) has DC-specific content requirements (see `refs/A5_6_vsv_dc.txt`).
- **T1.4**: driving-mode definitions added for DC.
- **T6.1.4, T11.1.7, T11.9.1**: DC additions to brake and electrical sections — T11.9 is **System Critical Signals**; the ASB signals and mission/AS indicators are SCS and must fail safe.
- **D1.5.1**: DC teams get a track walk before Trackdrive too.
- **D8**: Trackdrive regulations (endurance-style restart / red-flag procedure).
- **Table 7**: DC Skidpad has two Tmax rows (1.7 and 2.25 × Tmin).

---

## 9. Dates
- Competition: **19–24 January 2027**, Kari Motor Speedway, Coimbatore.
- Registrations closed.
- All document deadlines: "as defined on the competition website" — not in the rulebook. **Get them from the team's portal login and put them in `edr/00_deadlines.md`.**
