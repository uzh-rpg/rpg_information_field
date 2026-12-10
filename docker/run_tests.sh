#!/bin/bash
# Run every act_map / act_map_exp gtest binary (built in the image) and summarise.
# KNOWN_FAIL: upstream tests that fail independently of this environment; they are reported but
# do not make the demo fail.
#   VisCheckerTest.getVisIdxCam draws its "far plane" points with a random_device seed and expects
#   all 5 to be inside the FoV after a 90 deg rotation; with x,z in [-1,1] at y=10*dist_in that
#   holds only sometimes (fails ~3 out of 4 runs here: 38/50).
KNOWN_FAIL=${KNOWN_FAIL:-"VisCheckerTest.getVisIdxCam"}
source /ws/devel/setup.bash
cd /ws/src/rpg_information_field/act_map
pass=0; fail=0; failed=""; known=""; ntests=0
for t in /ws/devel/lib/act_map/test_* /ws/devel/lib/act_map_exp/test_*; do
  [ -x "$t" ] || continue
  n=$(basename "$t")
  timeout 1200 "$t" > /tmp/$n.log 2>&1; rc=$?
  ntests=$((ntests + $(grep -cE '^\[       OK \]|^\[  FAILED  \] [A-Za-z].*\(' /tmp/$n.log)))
  summ=$(grep -E '^\[  (PASSED|FAILED)  \]' /tmp/$n.log | tr '\n' ' ')
  if [ $rc -eq 0 ]; then pass=$((pass+1)); echo "[tests] $n OK  $summ"; continue; fi
  bad=$(grep -E '^\[  FAILED  \] [A-Za-z].*\(' /tmp/$n.log | awk '{print $4}')
  unknown=""
  for b in $bad; do [[ " $KNOWN_FAIL " == *" $b "* ]] && known="$known $b" || unknown="$unknown $b"; done
  if [ -n "$bad" ] && [ -z "$unknown" ]; then
    pass=$((pass+1)); echo "[tests] $n OK except known upstream failure(s):$bad"
  else
    fail=$((fail+1)); failed="$failed $n"; echo "[tests] $n FAIL(rc=$rc) $summ"; tail -5 /tmp/$n.log
  fi
done
echo "[tests] binaries passed: $pass, failed: $fail${failed:+ ($failed)}; test cases run: $ntests${known:+; known upstream failures:$known}"
mkdir -p /out/tests 2>/dev/null && cp /tmp/test_*.log /out/tests/ 2>/dev/null
[ $fail -eq 0 ]
