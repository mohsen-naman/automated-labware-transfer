#!/bin/zsh
# T039c: parts C, F and R, exactly as docs/tasks/T039c-items-crosstable.md (R from T039b-faults/command.txt)
cd .worktrees/coord
RUN=benchmark/runs/20261211-1339-T039c
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MKL_NUM_THREADS=1
date > "$RUN/start_end.txt"
# Part C
for I in cryo2 bottle100 bottle250; do .venv/bin/python tools/t034_check.py "$RUN/clean_$I" --items $I --transfers 100 --seed-base 39500000 --layout default > "$RUN/clean_$I.log" 2>&1 & done; wait
date >> "$RUN/start_end.txt"
# Part F
for I in cryo2 bottle100 bottle250; do .venv/bin/python tools/t034_faults.py "$RUN/faults_$I" --items $I --kinds missing,blocked,moved --cases 10 --seed-base 39600000 --layout default > "$RUN/faults_$I.log" 2>&1 & done; wait
date >> "$RUN/start_end.txt"
# Part R (T038 steps 1-2, at most 3 processes at a time)
for K in 0 1 2; do .venv/bin/python tools/t008_study.py "$RUN/V2-15/shard$K" --study V2-15 --shard $K/3 > "$RUN/log_V2-15_$K.txt" 2>&1 & done; wait
for K in 0 1 2; do .venv/bin/python tools/t008_study.py "$RUN/V2-50/shard$K" --study V2-50 --shard $K/3 > "$RUN/log_V2-50_$K.txt" 2>&1 & done; wait
.venv/bin/python tools/t014_render_compare.py "$RUN/replay" --clips v2_missing,v2_slip_lift,v2_slip_carry,v2_moved,v2_dne --check-only > "$RUN/replay.log" 2>&1
tail -2 "$RUN"/log_*.txt "$RUN/replay.log"
for S in V2-15 V2-50; do .venv/bin/python tools/t008_merge.py "$RUN/$S" "$RUN/$S/shard0" "$RUN/$S/shard1" "$RUN/$S/shard2" > "$RUN/merge_$S.txt" 2>&1; cat "$RUN/merge_$S.txt"; done
.venv/bin/python tools/t038_compare.py "$RUN" > "$RUN/compare.log" 2>&1; echo "exit $?" | tee -a "$RUN/compare.log"; cat "$RUN/compare.log"
date >> "$RUN/start_end.txt"
