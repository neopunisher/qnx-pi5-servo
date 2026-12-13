#!/bin/sh
# sim-test.sh - run ON the QNX target (QEMU, sim backend): exercises the
# dead-man lease, the watchdog, ownership, the choreography client and the
# loop under a CPU hog. Prints a transcript; exit status 0 = all checks passed.
set -u
# Use freshly copied binaries if present (e.g. scp'd to /tmp/bin)
[ -d /tmp/bin ] && PATH=/tmp/bin:$PATH
fail=0
check() { if eval "$2"; then echo "PASS  $1"; else echo "FAIL  $1"; fail=1; fi; }
pos() { servoctl get "$1" | sed -n 's/.*pos *\([0-9.]*\) us.*/\1/p' | cut -d. -f1; }

slay -f pwm-rp1d 2>/dev/null; sleep 0.3
pwm-rp1d -b sim -H -C 0 -w 300 -L /tmp/pins.csv </dev/null >/tmp/pwm-rp1d.log 2>&1
sleep 1
echo "--- 1. shell write, no lease: persists after the writer closes"
echo "ch0 2200" > /dev/servo/ctl; sleep 1.5
check "ch0 reached 2200 us" '[ "$(pos 0)" -ge 2199 ]'

echo "--- 2. kill -9 a client that holds ch1 mid-sweep -> glide to safe (1500)"
servoctl sweep 1 700 2300 2 > /tmp/sweep.out & SW=$!
sleep 1.3
servoctl get 1
check "ch1 held by sweeper" 'servoctl get 1 | grep -q held'
check "other client gets EBUSY" '! servoctl set 1 900 2>/dev/null'
kill -9 $SW; sleep 0.02; echo "after kill -9:"; servoctl get 1
sleep 1.5; servoctl get 1
check "ch1 back at safe 1500" '[ "$(pos 1)" = 1500 ]'
check "ch1 lease dropped" 'servoctl get 1 | grep -q free'

echo "--- 3. SIGSTOP the holder -> watchdog (300 ms) trips"
servoctl sweep 2 800 2200 2 > /dev/null & SW=$!
sleep 1.0; kill -STOP $SW; sleep 1.5; servoctl get 2
check "ch2 at safe after watchdog" '[ "$(pos 2)" = 1500 ]'
kill -9 $SW 2>/dev/null; sleep 0.2

echo "--- 4. choreography, 4 servos, 6 s"
servo-dance -p wave -t 6 &
DP=$!; sleep 3; servoctl get; wait $DP

echo "--- 5. loop timing under CPU hog (SCHED_RR 30, all CPUs, 15 s)"
servoctl stats -r
# the client runs above the hog (prio 40): a starved client would be caught
# by the watchdog instead - also a valid outcome, but not what we measure here
on -p 40 servo-dance -p steps -t 15 >/dev/null & DP=$!
cpuhog -t 15 -m 8 >/dev/null & HP=$!
wait $DP; wait $HP
cat /dev/servo/stats
servoctl stats
echo "--- pulses that reached the virtual pins (first lines of /tmp/pins.csv):"
sleep 0.3; head -5 /tmp/pins.csv; echo "... $(wc -l < /tmp/pins.csv) lines"
echo "--- daemon log"; cat /tmp/pwm-rp1d.log
exit $fail
