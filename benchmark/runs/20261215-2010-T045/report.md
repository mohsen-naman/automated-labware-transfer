# T045 report: official check of the item demo (media bottles and cryovials)

- **Task:** T045 (`docs/tasks/T045-item-demo-official.md`), protocol `benchmark/protocols/T035-protocol.md`, Addendum 4 (criteria D1–D7 of Addendum 2); commands from `docs/T035-design.md` §13.9, steps 1–6
- **Run by:** ALT Coordinator B, `.worktrees/coord-b`, branch `coord/T045`
- **Code:** main b1da1d9
- **Date:** 15 Dec 2026, 20:10–21:35 CET
- **Seeds:** SEED=45350000, JOBSEED=45350777
- **Tube part:** T=`benchmark/runs/20261211-1051-T035-demo`
- **Processes:** at most 3, one maths thread each
- **Verdict: pass.** All four Addendum 4 criteria hold.

## Tube library copy (Main Reviewer's choice b)

The reviewed tube library's `.json.gz` files are not committed, so `$T/library` in this folder held only `manifest.json`.
- **The copy:** `library/15`, `library/50` and `library/tasks` were copied from Coordinator A's folder (`.worktrees/coord/$T/library`, read only) with `cp -Rn`. They stay untracked here.
- **The check, before the build:**
  - the source `manifest.json` is identical to the committed one (cmp);
  - **224 of 224** files listed in the manifest match their manifest SHA-256 and size, with 0 mismatches and 0 missing;
  - `diff -rq` shows all 665 files in the copy identical to the source;
  - the 440 files not in the manifest are task and index files.

## Step 1: item library (`log: []`, max_branches ≤ 3)

| Lane | cryo2 L1 | cryo2 L2 | bottle100 L1 | bottle100 L2 | bottle250 L1 | bottle250 L2 |
|---|---|---|---|---|---|---|
| states | 20 | 38 | 9 | 16 | 10 | 18 |
| edges | 111 | 239 | 22 | 53 | 24 | 59 |
| max_branches | 2 | 2 | 2 | 2 | 2 | 2 |

`log: []`; wall time 3265 s (indicative). The states and edges equal §13.9's expected values.

## Step 2: item cell drawing

21 robot bodies, 28 meshes, faces 185489 → 39910, fk check 7.8e-16 m, 1.55 MB.

## Step 3: build

`demo built … : 15 files, 2.87 MB`, and `descend_turns_differ: []` for all 10 lanes. The build was not refused.

| File | Reviewed tube demo ($T/demo) | This run ($R/demo) |
|---|---|---|
| data-15.js | 7029d961d40f64458461e0d2c018188f19d22e3a625e9fa49f998d9a320959cc | identical |
| data-50.js | 27315bb98352cb81e1b7d09286e14aad1cbe66e92bc57b5d53d68c908b871b4c | identical |

Both are byte-identical by cmp and shasum (`data-sha-check.txt`).

## Steps 4–5: the 30 real item jobs, D1–D7

- **Jobs:** 30 lines `exit 0` (i00–i29).
- **Comparison:** `30 of 30 jobs pass`, all pass: True.
- **Worst values against the limits:**
  - boundary each 0.0 s (limit 0.05) and job end 0.0 s (limit 0.30);
  - cycle 0.0 s (limit 0.05);
  - job and finish 0.0 s (limit 0.30);
  - path 0.595° (limit 2.0) and 7.18 mm (limit 10).
- **Failing jobs:** none.

## Step 6: browser

```
file: ran pass fit pass taps pass targets pass job_screen pass check pass live pass view pass pause pass stop pass swap pass report pass downloads pass local pass words pass items pass hook pass
web: ran pass fit pass taps pass targets pass job_screen pass check pass live pass view pass pause pass stop pass swap pass report pass downloads pass local pass words pass items pass hook pass
size 2.88 MB (limit 20.0), manifest ok; all pass: True
```

## Demo files (`$R/demo/`, from `demo-manifest.json`; total 2,870,869 bytes)

| File | Bytes | SHA-256 |
|---|---|---|
| app.css | 7,772 | afd01b9b6adf830d28893596b990c3c8a04cad9b37c020259736e73e7492b2ff |
| app.js | 47,681 | 30894e4a588e917db723fe10d69e79370e3d01a02b49dae30ba880ac71eb5f8e |
| data-15.js | 1,267,038 | 7029d961d40f64458461e0d2c018188f19d22e3a625e9fa49f998d9a320959cc |
| data-50.js | 279,922 | 27315bb98352cb81e1b7d09286e14aad1cbe66e92bc57b5d53d68c908b871b4c |
| data-bottle100.js | 128,061 | db20793e86ae90afb24e96433bd49ef10f46bbcf640bdeaa9850c6f1755e348f |
| data-bottle250.js | 137,665 | 12fbdf098371c74ceca63046150dbbb6421fe69f14e919548184e17ddff6f2ba |
| data-cell.js | 563,005 | f43024a14984daf970329657ce5d879d79a1eae1e0fe8a213e6b4f3e66ce17fa |
| data-cryo2.js | 352,145 | 598f863ef6c4b3ace01038d85fcb706f37c9f0041a1b30460247da315be11870 |
| demo.js | 9,187 | 3c03ec1af18424a040e68bcb03bd9a8932a047dfce594a372453d5fdae52e326 |
| engine.js | 45,039 | 5409e180b40346fd4c7ca5f80b1dfa51a15ff3b1f4345fbeb6f8e35810a92d87 |
| index.html | 888 | 6f871fa8ddac520afa3a677ead4cf37733e94e9f6eb4ef03d88fdcec8cbce943 |
| report-css.js | 2,541 | 03cb65723581935a80393afbddad8c2fa7c2b60b6f2cb0456d8848e16fa9eb0e |
| robot-model-licence.txt | 2,994 | 09816f0b42f74fa4af48f2b4d26c6954f7951960792087cd7362b8eb7aa2a0ed |
| style.css | 13,141 | 31481a29e560610d5ed0107348f329a44c4b3ded18cd9afbf394cc2de7a5bcb3 |
| view3d.js | 13,790 | 96f47f5943a74bb6a334cde40192d8149eee690b091c7940a290e1750cf5ebd0 |

`demo-manifest.json` itself: 83b7d494a6502341c83f5ffb35f8b3305ae5257ab2a4ebeed136dce1076e97ac

## Committed and not committed

**Committed:**
- the report, `env.txt`, `command.txt`, `start_end.txt` and `data-sha-check.txt`;
- the step logs;
- `jobs/jobs.json` and `jobs/i*.log`;
- `compare/` (JSON and `compose.cjs`);
- `browser/summary.json` and the downloaded CSVs;
- `library-items/manifest.json`;
- `cell-items.json` (SHA-256 b6cfff408086f33c6cb6bff2f3ffdb28ad6fb267937f4751058e02f508f304f1);
- the whole `demo/` folder.

**Not committed.** Hash = SHA-256 of the sorted list of "sha256  path" lines:

| Files | Count | Bytes | Hash |
|---|---|---|---|
| library-items `.json.gz` | 111 | 8,595,062 | e8b58f6cf12aec0cee1c9bf925f9e82b94ed7dc6168852643326228052037033 |
| library-items other JSON (tasks, indexes) | 117 | 242,341 | da36a9981f0bb19d0d33eb0fc6e3a2300cb46d261beaa94cbf6f6030679d3cfe |
| library-items per-task `.log` | 111 | 66,819 | 68449421532f05abf6edaea6a9515e75f1f88cafba81d864eb2e5ca33e66aa8f |
| jobs `.json.gz` traces | 30 | 37,839,271 | 3ad06e5deab57b12cb5e5303e6272a2858fd026333d2a0b342ab6a75b50ff92d |
| browser `.png` screenshots | 35 | 3,466,653 | c850beb04c9561a36f256b641327ee070456506c0f082db29bb9ebaaa5c4b8b5 |

`library-items/manifest.json` (committed) holds the SHA-256 of each library file: b4b3c016f08b1075e62b20dfcae9f11933ff7331fa56ebb2dab4b43c916e01bc.
