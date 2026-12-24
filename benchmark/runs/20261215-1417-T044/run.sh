#!/bin/bash
# T044 (T037 addendum T044), ALT Coordinator; run from .worktrees/coord on coord/T044 (main 5116815)
D=benchmark/runs/20261215-1417-T044
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MKL_NUM_THREADS=1
P=".venv/bin/python tools/t037_eval.py"; S="--seed-base 38000000 --agents v4,v5 --threads 1"
st(){ echo "$(date '+%F %T') $*" >> $D/start_end.txt; }
st start
.venv/bin/python tools/t014_render_compare.py "$D/replay" --clips v2_missing,v2_slip_lift,v2_slip_carry,v2_moved,v2_dne --check-only > $D/replay.log 2>&1; echo "exit $?" >> $D/replay.log; st replay done
$P t029 $D/t029_a --range 0-66 $S > $D/t029_a.log 2>&1 &
$P t029 $D/t029_b --range 67-133 $S > $D/t029_b.log 2>&1 &
$P t029 $D/t029_c --range 134-199 $S > $D/t029_c.log 2>&1 &
wait; $P merge $D/t029 $D/t029_a $D/t029_b $D/t029_c > $D/merge_t029.log 2>&1; st t029 done
$P d455 $D/k1_a --range 0-99 $S > $D/k1_a.log 2>&1 &
$P d455 $D/k1_b --range 100-199 $S > $D/k1_b.log 2>&1 &
$P d455 $D/k1_c --range 200-299 $S > $D/k1_c.log 2>&1 &
wait; $P merge $D/k1 $D/k1_a $D/k1_b $D/k1_c > $D/merge_k1.log 2>&1; st k1 done
$P d455 $D/n10_a --range 0-49 --input n10 $S > $D/n10_a.log 2>&1 &
$P d455 $D/n10_b --range 50-99 --input n10 $S > $D/n10_b.log 2>&1 &
$P d455 $D/n10_c --range 100-149 --input n10 $S > $D/n10_c.log 2>&1 &
wait; $P merge $D/n10 $D/n10_a $D/n10_b $D/n10_c > $D/merge_n10.log 2>&1; st n10 done
$P d455 $D/f15_a --range 0-66 --full rack15 $S > $D/f15_a.log 2>&1 &
$P d455 $D/f15_b --range 67-133 --full rack15 $S > $D/f15_b.log 2>&1 &
$P d455 $D/f15_c --range 134-199 --full rack15 $S > $D/f15_c.log 2>&1 &
wait; $P merge $D/f15 $D/f15_a $D/f15_b $D/f15_c > $D/merge_f15.log 2>&1; st f15 done
{ echo "load at end:"; uptime; } >> $D/env.txt
