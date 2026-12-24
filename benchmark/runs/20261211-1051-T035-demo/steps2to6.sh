#!/bin/zsh
# Runs §12.10 steps 2, 2b, 3, 4, 5, 6 after steps 1 and 1b, stopping if a library summary has max_branches > 3 or a non-empty log.
cd .worktrees/coord
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MKL_NUM_THREADS=1
R=benchmark/runs/20261211-1051-T035-demo
SEED=35310000; JOBSEED=35310777
# wait until steps 1 and 1b have finished (no recorder running for this run, and the item log exists, checked twice 60 s apart)
while true; do
  if ! pgrep -f "record_library.py $R/" >/dev/null && [ -f $R/library-items.log ]; then
    sleep 60; pgrep -f "record_library.py $R/" >/dev/null || break
  fi
  sleep 300
done
for L in library library-items; do
  .venv/bin/python -c "
import json,sys
lines=[l for l in open('$R/$L.log') if l.startswith('{') and '\"max_branches\"' in l]
if not lines: print('$L: no summary line'); sys.exit(1)
s=json.loads(lines[-1]); m=max(s['max_branches'].values()) if isinstance(s['max_branches'],dict) else s['max_branches']
print('$L', 'states', s['states'], 'edges', s['edges'], 'max_branches', s['max_branches'], 'log', s['log'])
sys.exit(0 if m<=3 and not s['log'] else 1)
" || { echo "STOP: $L summary fails the 12.10 stop rule"; exit 1; }
done
date; echo "# 2"; .venv/bin/python operator_ui/demo/export_cell.py $R/cell.json --seed-base $SEED --official > $R/cell.log 2>&1; echo "exit $?"; tail -2 $R/cell.log
echo "# 2b"; .venv/bin/python operator_ui/demo/export_cell.py $R/cell-items.json --seed-base $SEED --official --cell items > $R/cell-items.log 2>&1; echo "exit $?"; tail -2 $R/cell-items.log
echo "# 3"; .venv/bin/python operator_ui/demo/build.py $R/library,$R/library-items $R/cell.json,$R/cell-items.json $R/demo --official > $R/build.log 2>&1; rc=$?; echo "exit $rc"; tail -12 $R/build.log; [ $rc -eq 0 ] || exit 3
date; echo "# 4"; .venv/bin/python tools/t035_demo_check.py jobs $R/jobs --official --seed-base $SEED --job-seed $JOBSEED --n 40 --items 30 --procs 6 > $R/jobs.log 2>&1; echo "exit $?"; grep -c 'exit 0' $R/jobs.log; tail -3 $R/jobs.log
date; echo "# 5"; .venv/bin/python tools/t035_demo_check.py compare $R/demo $R/jobs $R/compare > $R/compare.log 2>&1; echo "exit $?"; grep -v ' pass' $R/compare.log | tail -20
date; echo "# 6"; .venv/bin/python tools/t035_demo_check.py browser $R/demo $R/browser > $R/browser.log 2>&1; echo "exit $?"; tail -5 $R/browser.log
date
