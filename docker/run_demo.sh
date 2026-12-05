#!/bin/bash
# TOWR replication demo: upstream hopper example + upstream gtest unit tests +
# multi-robot / multi-terrain gait-and-trajectory optimization (docker/towr_demo.cc).
set -u
B=/opt/towr_build
rc=0
echo "[demo] === 1/3 upstream unit tests (towr-test: dynamic model/constraint derivatives) ==="
if [ -x $B/towr-test ]; then $B/towr-test || rc=1; else echo "[demo] towr-test not built"; rc=1; fi
echo "[demo] === 2/3 upstream example (towr-example: one-legged hopper, IPOPT) ==="
$B/towr-example > /tmp/hopper.log 2>&1; erc=$?
grep -E "EXIT:|Total .*seconds|Number of Iterations" /tmp/hopper.log
tail -8 /tmp/hopper.log
if [ $erc -ne 0 ] || ! grep -q "EXIT: Optimal Solution Found" /tmp/hopper.log; then echo "[demo] hopper example FAILED"; rc=1; else echo "[demo] hopper example OK"; fi
echo "[demo] === 3/3 gait + trajectory optimization over robots and terrains ==="
$B/towr-demo || rc=1
echo "[demo] OVERALL RESULT: $([ $rc -eq 0 ] && echo PASS || echo FAIL)"
exit $rc
