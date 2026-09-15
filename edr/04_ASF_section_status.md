# ASF — what the template actually asks for, section by section

Source: `refs/FB2027_ASF_Template_V1.0.pdf`, released **15-09-2026** (today), 15 pp.
Footer calls itself "an ASF template candidate prepared from the FB2027 Rules V1.2 and
the supplied FSG26 ASF documents" — *candidate*, so expect a V1.1.

---

## The one-line read

**It is the "Autonomous SAFETY Form", and it is a brake document.** Seven of ten
sections are about the ASB/EBS — hydraulics, relays, flowcharts, the shutdown circuit.
The perception/planning/control stack gets one short-answer box (1.2). Nearly
everything the form demands is **hardware that does not exist yet.** The ASR authors it,
but the content comes from whoever designs the EBS, the safety PCB and the LV harness.

## Hard-fail conditions (page 1, "Requirements")

| Trigger | Consequence |
|---|---|
| Any CAD render / photo missing in section 3 | that section fails by default |
| Any table not filled, or template format changed | **whole ASF fails by default** |
| Any part/heading left without content | that section fails |
| No changelog on a revised submission | that section fails |
| Deleting any row or column | prohibited — leave blank instead |
| Links to video/audio | prohibited |
| Table of contents not hyperlinked | non-compliant |

**Formatting is mandatory, not advisory:** Tahoma throughout. Title 16 · content 10 ·
H1 18 · H2 14 · H3 12 · answer text 12 with **only the YES/NO in bold**. Version colours:
**V1 black, V2 red, V3 blue, V4 green** — every revision's new text in that version's colour.
Section 4's diagram **must be drawn in Rexroth Scheme Editor** (free download from Bosch
Rexroth) with **DIN ISO 1219** hydraulic/pneumatic symbols.

## Section-by-section: what we have

Status: **now** = can be written today from existing work · **partial** = concept exists,
hardware specifics missing · **blocked** = needs a design decision or a part that has
not been chosen.

| § | Title | Asks for | Status | Source / what is missing |
|---|---|---|---|---|
| 1.1 | Team & vehicle info | Car #, team, uni, ASR, contact, version | **now** | you |
| 1.2 | AS architecture — short description | Concise text: major AS functions + interfaces, YES/NO | **now** | `03_architecture.md` diagram 1, written up as prose. This is the *only* place the software stack lives. |
| 1.3 | ASB architecture — short description | EBS, brake-energy path, supervision concept, redundancy | **blocked** | EBS architecture is unchosen (pneumatic vs spring-applied). `ARCHITECTURE.md` Layer 3 has the concept; the specifics do not exist. |
| 1.4 | Manual / autonomous interface | How manual and auto interface with steering + braking; ASMS/SDC/ASB conditions | **partial** | Conditions are in `01_DC_rulebook_notes.md` §5 items 3–5 (T14.4.1, T14.5.5, T14.6.2). Mechanism (clutch / decoupler, "highest pressure wins" hydraulics) not designed. |
| 1.5 | AS status / mission interfaces | ASSI, AS Emergency indication, AMI implementation references | **partial** | Logic exists (`control_gui` ASSI colours match T14.9.1). Hardware — the three lights, buzzer, AMI, mission selector — not built. |
| 1.6 | Abbreviations | Fill the blank rows | **now** | Add: ASC, ASSI, AMI, ASR, ASRQ, BSPD, LOTO, TS, AIR, TSMS, IMD, BOTS, R2D, DOO, CAN, INS, EKF, MPC. |
| 2 | T14/T15 compliance table | YES/NO + explanation + page ref for **17 rule groups** | **partial** | Explanations can be pre-drafted from `01_DC_rulebook_notes.md` §5–6. **Every YES needs a page reference into sections 3–8, so the table cannot be finished before they are.** Software-side YESes available now: T14.10 (4 DC missions — but EBS Test, Inspection, Manual are missing), T14.8 timing (verify 5 s/3 s), T14.9 logic. |
| 2.1 | Rule-to-document cross-reference | 14 rules → ASF section/figure + evidence | **blocked** | Same dependency. |
| 3 | ASB mechanical assembly drawings | CAD of every ASB assembly, load paths, multi-view, cut-aways, one per page, sensors named, pre-load securing shown, seals annotated | **blocked** | No ASB CAD exists. Needs the mechanical team. |
| 4 | ASB hydraulic/pneumatic overview | Full energy path storage→calipers, **every component with part type, manufacturer, part number, max pressure**, pressure levels annotated, redundant circuits distinguishable, **Rexroth Scheme Editor, DIN ISO 1219** | **blocked** | Needs the EBS designed and parts ordered. Table 4.2 cannot contain placeholders — forged/incorrect data is de-registration (A5.2.5). |
| 5 | ASB high-level block diagram | Supervision → ASB/EBS → brakes; all ECUs incl. watchdogs; non-ASB ECUs involved; RES interface; SDC; **+/GND supply of EBS actuators; EBS activation relay manufacturer + part number** | **partial** | `03_architecture.md` diagram 2 is ~70 % of this. Missing: named ECUs, watchdog, relay part number, supply polarity, sensor→supervisor signal path. |
| 5.3 | Cross-reference table | ASB supervisor, EBS actuator, ASB sensor, EBS relay, SDC, brake energy storage → team identifiers | **blocked** | Needs the parts named. |
| 6 | ASB initial checkup flowchart | ASMS on → AS Ready: every check, **sensor + comparison value with units (bar)**, states/decisions/transitions; table 6.3: ASB operation, pressure build-up, redundancy check, sensor plausibility, watchdog, failure reaction | **blocked** | This is the T15.3.1 self-check, which runs on the T15.3.3 safety PCB. **The PCB does not exist.** The software `actuator_plant` has a command-timeout failsafe and the APPS/BSE interlock — analogues, not the thing. |
| 7 | ASB continuous monitoring flowchart | Monitoring after the initial check; table 7.2 = eight T15.3/T15.4 YES/NOs with parameters; **7.3 monitoring matrix: signal, threshold, failure reaction, ASF ref** | **blocked** | Same PCB. The *shape* is knowable now (brake pressure vs setpoint, SDC state, EBS supply voltage, actuator feedback, heartbeat) but thresholds need real sensors. |
| 8 | LV brake & steering actuator supply schematic | LV source, LVMS, ASMS, AS ECU supply, steering + brake actuator supply, EBS supply, **RES bypass relay with manufacturer, part number, safety certification, forcibly-guided contact proof** | **blocked** | Electrical design not started. **The forcibly-guided safety relay (T14.3.5) is a specific safety-rated part — this is the longest-lead item on the whole form. Order it first.** |
| 9 | Submission checklist | 11 YES/NOs | process | — |
| 10 | Changelog | Section / version / change / date | process | Keep from V1. |

**Count: 3 sections now, 4 partial, 8 blocked.** Every blocked one is blocked on the same
three things: the **EBS design**, the **safety PCB**, and the **LV harness with a named
safety relay**.

## Consequences for the plan

1. **The ASF is not a software document.** Weeks of simulator work do not fill it. Section
   1.2 is a paragraph. Reallocate the ASR's time toward the ASB with the mechanical and
   electrical teams, or the form cannot be submitted on time.
2. **Three decisions unblock eight sections:**
   - EBS architecture: pneumatic cylinder + reservoir (FSG mainstream) vs spring-applied.
   - Safety PCB: microcontroller choice + which signals it watches (drives §6, §7).
   - Safety relay part number (drives §8, §5.1.11).
3. **Get an FSG Academy account** (free) and pull `fsg.one/handson-asf` (ASF examples +
   templates) and `fsg.one/as-guide` (AS beginner's guide). The FB template says "refer
   to FSG ASF Guidelines" and is built from the FSG26 documents, so the FSG examples are
   the closest thing to a worked answer key. Both are login-walled; I could not fetch them.
4. **Install Rexroth Scheme Editor now** and learn DIN ISO 1219 symbols — §4 is
   mandatory in that tool and it is not a five-minute drawing.
5. **Do not put placeholder part numbers in tables 4.2 / 5.3 / 8.2.** A5.2.5 treats
   incorrect data as forgery → de-registration. Leave blank and mark the changelog.

## What can be drafted this week regardless
- §1.2 AS architecture prose (from diagram 1).
- §1.6 abbreviations.
- §2 explanation text for every T14 row (page refs added later).
- §5 block diagram skeleton from diagram 2, boxes named, part numbers left blank.
- §6 / §7 flowchart *structure*: states, decisions, which sensor each decision reads —
  thresholds as "TBD (bar)" in the changelog-tracked sense, not in the tables.
- §7.3 monitoring matrix rows: signal names + failure reactions; thresholds pending.
