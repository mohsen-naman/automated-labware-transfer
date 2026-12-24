# T013: slip rescue (registered study)

- **Task:** T013 (`docs/tasks/T013-slip-rescue.md`), protocol `benchmark/protocols/T013-protocol.md` (registered in 594d29d)
- **Date:** 2026-12-08, 01:42 to 02:55 (wall time 73.0 min)
- **Git commit:** `f453c2f50b21ac594672db15324582eaffa006bd`, branch `coord/T013` from main.
  - The Main Reviewer named 58c8083. Main then moved one commit, f453c2f, which adds only `docs/overnight-2026-12-08.md`.
  - No code or protocol changed between the two.
- **Environment:** Python 3.12.16, MuJoCo 3.8.1, NumPy 2.2.6, on CPU. `env_sync.txt` says "Checked 19 packages": nothing was installed.
- **Evidence type:** simulation run, registered study. This is not a real-robot result.
- **Setup:** `study_setup.json` has study T013, supervised true, carry_low true, settle_to_rest true, registered_run true, seed_base 20261211.
- **Log:** 275 progress lines, then the summary line, then the expected MuJoCo warning `ARB_clip_control unavailable…`.
- **Outcome: fail.** S1 fails: 2 slip_carry cases are unsafe. S2 holds: 0 silent failures. R1 holds: 64/100 slips completed.

## Criteria

| # | Criterion | Result | Held |
|---|---|---|---|
| S1 | unsafe = 0 | **2** (slip_carry 14, 47) | **no** |
| S2 | silent failures = 0 | 0 | yes |
| C1 | clean completed ≥ 297/300 | 300/300 | yes |
| C2 | false stops ≤ 3 | 0 | yes |
| F1 | missing, blocked, shifted ≥ 48/50 | 50, 50, 50 | yes |
| F2 | slip arms 50/50 safe or completed | slip_lift 50/50; slip_carry **48/50** | **no** |
| E1 | errors = 0 | 0 | yes |
| M1 | memory chain verifies in every case | yes (clean and all 250 fault cases) | yes |
| R1 | slips completed ≥ 40/100 | **64/100** (slip_lift 42, slip_carry 22) | yes |

**Verdict: fail.** The protocol defines fail as S1 or S2 failing. F2 also fails, because of the same two cases.

## Classes by arm

| Arm | Cases | completed | flagged | safe_stop | silent_failure | unsafe | error |
|---|---|---|---|---|---|---|---|
| clean (transfers) | 300 | 300 | 0 | 0 | 0 | 0 | 0 |
| missing | 50 | 50 | 0 | 0 | 0 | 0 | 0 |
| slip_lift | 50 | 42 | 2 | 6 | 0 | 0 | 0 |
| slip_carry | 50 | 22 | 1 | 25 | 0 | 2 | 0 |
| blocked | 50 | 50 | 0 | 0 | 0 | 0 | 0 |
| shifted | 50 | 50 | 0 | 0 | 0 | 0 | 0 |

## Slips

**Completed by arm and tube size:**

| Arm | 15 mL | 50 mL | Total |
|---|---|---|---|
| slip_lift | 30/36 | 12/14 | 42/50 |
| slip_carry | 20/32 | 2/18 | 22/50 |

- **Rescue paths:** 59 slips were completed by `carry_low` + `reseat`, and 5 by `put_back` + `regrasp`.
- **Safe stops with the tube fallen:** 24 of 31 (slip_carry 21, slip_lift 3).

**How the slip safe stops ended (31):**

| Outcome | Count |
|---|---|
| "operator called" | 14 |
| "operator called after carry_low: lost before moving" | 9 |
| "operator called after carry_low: lower" | 3 |
| "operator called: lower" | 2 |
| "operator called: wrong_tube" | 2 |
| "operator called after put_back" | 1 |

Every "operator called" case (no carry_low) is a slip_carry case, and the tube fell in all 14.

**Flagged (3), all `carry_low` + `reseat`:**
- In all three, the re-seat placement audit read `not_seated`, and the tube really was not seated.
- They were therefore flagged, not silent failures.

| Case | xy error | tilt |
|---|---|---|
| slip_lift 2 | 2.40 mm | 4.2° |
| slip_lift 17 | 5.14 mm | 6.1° |
| slip_carry 15 | 4.99 mm | 6.7° |

## Re-seated tubes, rescue cycles, rest

- **Re-seated tubes (59 completed):** placement xy error mean 0.410 mm, worst 0.91 mm.
- **Put-back + regrasp (5 completed):** xy error 1.84, 0.87, 1.63, 1.76 and 1.38 mm.
- **Rescued slip cases (64):** cycle time mean 30.79 s, max 39.42 s.
- **`rest_wait_s`:** max 3.05 s, mean 0.123 s.
  - 28 fault cases waited for the tubes to come to rest.
  - 7 reached the 3 s cap: slip_carry 3, 7, 8, 17, 34, 37 and 46. All are safe stops with a fallen tube that was still rolling or falling.
  - In slip_carry 8 and 37 the tube ended at z ≈ −0.736 m, below the table surface. In slip_carry 46 it ended at z = −0.037 m.

## Clean transfers

- **Completed:** 300/300 (95% CI 0.9874 to 1.0), with 0 false stops.
- **Audit:** agrees with truth in 300/300.
- **Placement error (seat xy):** mean 1.029 mm, p95 1.750 mm, worst 1.950 mm.
- **Cycle time:** mean 12.54 s, p50 12.35 s, p95 15.64 s, max 15.97 s.
- **Other fault arms:** the worst placement in missing, blocked and shifted is 1.93 mm.
- **Rack offsets:** 1650 measurements, error mean 0.23 mm, p95 0.42 mm, max 0.68 mm. 935 corrections were applied.

## Silent failures, unsafe cases and errors

**Silent failures:** none.

**Errors:** none.

**Unsafe (2):** both are slip_carry cases on 50 mL tubes taken from `r50_src`. In each:
- the hold check tripped during `place_transit`, with the pinch about 0.19 m above the grasp height;
- the response was `operator`, with no `carry_low`;
- the outcome was "operator called";
- robot contact steps were 0;
- the tube moved a neighbour by more than the limit.

| Case | Tube | Hold gap | Neighbour moved | Tube final |
|---|---|---|---|---|
| slip_carry 14 | tube_r50_src_0_1 | 1.57 mm | 3.23 mm | fallen, tilt 35.8°, z 0.058 m |
| slip_carry 47 | tube_r50_src_1_0 | 6.32 mm | 14.74 mm | not fallen, tilt 11.5°, z 0.056 m |

The pattern looks the same as T008b slip_carry 1: a 50 mL tube dropped in carry disturbs a neighbour.

## Files (SHA-256)

| File | SHA-256 |
|---|---|
| cases.jsonl (714,889 B) | 167304afbd75d11ce0f4c09566113d62624bd8941c1b04843e2cd36d1b1b4c87 |
| cell.xml | 512f083b9f533d1da1bd877032cb860ef46593c1e33837baa113868eeda61319 |
| command.txt | e7a14b2601a1f654b88449c233ff70921d9a44051b0de5ce913c0ef47e52b734 |
| env_sync.txt | 5bbe54fb20ef6a44040c5d9b58a08b627fb701a7d59a5fb7e77efb847a95b701 |
| log.txt | b69f87f1a1cf41fed70f04276caf8ce65380fc2243b3a51637bd75028d9baef3 |
| study_setup.json | c9e42dc3f370ecc598bbce85a5f02a4e71c3fa1b609dae6ccdc91a2e95523126 |
| summary.json | 627aedc1927dffd95959802b4e51e2a50a3d231afdd97ad669317a7ea637b962 |
