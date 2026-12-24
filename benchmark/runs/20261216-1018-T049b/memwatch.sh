#!/bin/zsh
# T049b memory watch: every 30 s log free memory; below 20 % pause (SIGSTOP) every descendant of the run script, resume (SIGCONT) at 30 % or more
ROOT=$1; LOG=$2; paused=0
desc() { local p; for p in $(pgrep -P $1); do echo $p; desc $p; done }
while kill -0 $ROOT 2>/dev/null; do
  f=$(memory_pressure -Q | sed -n 's/.*percentage: \([0-9]*\)%.*/\1/p')
  if [[ $paused == 0 && $f -lt 20 ]]; then P=($(desc $ROOT)); kill -STOP $P; paused=1; echo "$(date +%T) free $f% PAUSED ${P[*]}" >> $LOG
  elif [[ $paused == 1 && $f -ge 30 ]]; then P=($(desc $ROOT)); kill -CONT $P; paused=0; echo "$(date +%T) free $f% RESUMED ${P[*]}" >> $LOG
  else echo "$(date +%T) free $f%" >> $LOG; fi
  sleep 30
done
echo "$(date +%T) run ended" >> $LOG
