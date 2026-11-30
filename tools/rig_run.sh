#!/bin/bash
# Start one experiment exactly as the website does (MQTT pendulum/cmd), follow the Pi's daemon log,
# and count the telemetry the website receives. Sends Stop if the run outlasts MAXSEC.
# Usage: bash tools/rig_run.sh EXPERIMENT [MAXSEC=100]     MOVES THE CART: someone must be at the rig.
EXP=$1; MAXSEC=${2:-100}
K=${SSH_DIR:-$HOME/.ssh}   # config, id_ed25519, known_hosts for sciencelabtoyou.com
ssh -F $K/config -i $K/id_ed25519 -o UserKnownHostsFile=$K/known_hosts -o BatchMode=yes sciencelabtoyou.com "EXP=$EXP MAXSEC=$MAXSEC bash -s" <<'EOF'
L=/tmp/run_$EXP.journal; T=/tmp/run_$EXP.telemetry
timeout $((MAXSEC+30)) mosquitto_sub -h localhost -p 1885 -t raspi/to_django > $T 2>/dev/null & SUB=$!
timeout $((MAXSEC+25)) ssh -o BatchMode=yes pendulum "journalctl -u dac_daemon -f -n 0 --no-pager -o cat" > $L 2>&1 & JRN=$!
# ESP32 USB log: dac_daemon owns the port and writes each run to ~/picontrol/logs/<time>_Sim_<EXP>.log
# (firmware runs: *_SwingBal.log). Opening the port here as well split the data between two readers.
E=/tmp/run_$EXP.esp32
sleep 2
mosquitto_pub -h localhost -p 1885 -t pendulum/cmd -m "{\"command\":\"sta\",\"experiment\":\"$EXP\",\"parameters\":{}}"
t0=$(date +%s); result=TIMEOUT
while [ $(( $(date +%s) - t0 )) -lt $MAXSEC ]; do
  sleep 1
  if grep -q -E "Experiment stopped/crashed|Model not found|Failed to launch|Homing timed out" $L; then result=ENDED; break; fi
done
if [ $result = TIMEOUT ]; then mosquitto_pub -h localhost -p 1885 -t pendulum/cmd -m '{"command":"sto"}'; sleep 3; fi
sleep 2; kill $SUB $JRN 2>/dev/null; wait 2>/dev/null
echo "##### $EXP: $result after $(( $(date +%s) - t0 ))s"
grep -E "Homing complete|Launched|Experiment running|stopped/crashed|closed the Simulink run|not found|Failed|ERROR|WARNING|timeout|Stop" $L | sed 's/^.*INFO: //;s/^.*\[DAC DAEMON\] //'
ssh -n -o BatchMode=yes pendulum "f=\$(ls -t ~/picontrol/logs/*_Sim_$EXP.log ~/picontrol/logs/*_SwingBal.log 2>/dev/null | head -1); echo \"== \$f\"; cat \"\$f\"" > $E 2>&1
echo "ESP32 $(head -1 $E) ($(grep -c ' D ' $E) data lines):"; tail -n +2 $E | grep -v "^.\{9\}D " | cut -c10- | uniq -c | awk '$1>3{print "  x"$0; next}{print}' | head -30 | sed 's/^ *//'
python3 - $T <<'PY'
import sys, json
rows = []
for l in open(sys.argv[1]):
    l = l.strip()
    if not l: continue
    try:
        txt = bytes(int(b) for b in l.split()).decode() if l[0].isdigit() else l
        rows.append({k: float(v) for k, v in json.loads(txt).items()})
    except Exception: pass
if not rows: print("telemetry: NONE received"); sys.exit()
t=[r.get("time",0) for r in rows]; x=[r.get("position",0) for r in rows]; a=[r.get("angle",0) for r in rows]
# models name their fields differently (CartControl sends desired/voltage, no angle/control): summarise them all
u=[r.get("control", r.get("voltage", 0)) for r in rows]
keys = [k for k in rows[-1] if k != "time"]
rng = " | ".join(f"{k} {min(r.get(k,0) for r in rows):+.3f}..{max(r.get(k,0) for r in rows):+.3f}" for k in keys)
print(f"telemetry: {len(rows)} msgs, t {t[0]:.1f}..{t[-1]:.1f}s | {rng} | position end {x[-1]:+.3f} m")
fr = next((i for i in range(len(x)-1, 0, -1) if (x[i], a[i]) != (x[i-1], a[i-1])), 0)
if len(x) - fr > 20 and max(abs(v) for v in u[fr:]) > 0.05:
    print(f"  WARNING: position/angle frozen for the last {len(x)-fr} samples ({(len(x)-fr)*0.1:.1f}s) while the model still commands up to {max(abs(v) for v in u[fr:]):.2f} V: ESP32 stopped the motor (check the ESP32 lines above)")
elif len(x) - fr > 20:
    print(f"  note: nothing moved for the last {(len(x)-fr)*0.1:.1f}s and the command was ~0 V (model idle)")
PY
EOF
