#!/usr/bin/env python3
# =============================================================================
# Pi DAC Daemon
# Version: 2.0
# Description: Manages MCP4725 DAC and Pi GPIO pins for inverted pendulum system.
#              Sets DAC to 2.5V (motor neutral) at startup and whenever Simulink
#              is not running. Monitors Simulink process and reclaims DAC on exit
#              or crash. Pulses GPIO pins for homing and stop triggers.
#              MQTT subscriber runs in background thread — listens for commands
#              on pendulum/cmd and publishes status to pendulum/status.
#              Supports JSON commands to launch experiments with parameters.
#
# DAC:
#   MCP4725 at I2C bus 1, address 0x60
#   Vref measured at 5.14V — used for accurate voltage scaling
#   2.5V neutral = DAC value 2000 (calibrated)
#
# GPIO (Pi 5, using lgpio), single-board ESP32 (cart/cart_single, Simulink mode):
#   GPIO 16  (Pin 36) → ESP32 GPIO  4 : start pulse (the ESP32 homes and opens a Simulink run)
#   GPIO 20  (Pin 38) → ESP32 GPIO  5 : stop pulse
#   GPIO 13  (Pin 33) ← ESP32 GPIO 18 : HIGH while a Simulink run is open
#   The motor command goes to the ESP32 over UART (/dev/ttyAMA0), sent by the
#   Simulink model. The MCP4725 DAC is no longer fitted: DAC writes are skipped
#   when it is absent (dac_probe at startup).
#
# MQTT:
#   Broker : sciencelabtoyou.com:1885 (anonymous)
#   Subscribe : pendulum/cmd    — JSON: {"command":"sta","experiment":"ModelName","parameters":{...}}
#                                 JSON: {"command":"sto"}
#                                 plain: "home"
#   Publish   : pendulum/status — payloads: "online", "offline", "homing",
#                                 "running:ModelName", "stopped"
#
# Firmware experiments (esp32_usb.py):
#   Website experiments in esp32_usb.FIRMWARE_EXPERIMENTS (SwingHoldPendulum ->
#   the ESP32's own "SwingBal" swing-up & balance) run on the ESP32 itself,
#   started over its USB serial port. Its data lines are published as telemetry
#   on raspi/to_django, like the Simulink models do. Every other experiment is a
#   Simulink model, below.
#
# Experiment launch:
#   Parameters written to /home/owlsley/picontrol/params/params.json
#   Model launched as: sudo /home/owlsley/picontrol/models/<exp>.elf
#   Simulink reads params.json via Initialize Function block at startup
#
# Usage:
#   python3 dac_daemon.py
#   or as a systemd service (see bottom of file for unit file template)
# =============================================================================

import time
import subprocess
import lgpio
import smbus2
import logging
import sys
import json
import os
import threading
import paho.mqtt.client as mqtt

import esp32_usb

# =============================================================================
# Configuration
# =============================================================================

# I2C
I2C_BUS         = 1
MCP4725_ADDR    = 0x60
VREF            = 5.14      # measured/calibrated Vref on this specific MCP4725 module
NEUTRAL_VOLTAGE = 2.5       # volts — motor controller idle

# GPIO chip (Pi 5 uses gpiochip0 / pinctrl-rp1)
GPIO_CHIP       = 15 # this was previously 0, but it should be 15 for the Pi 5 ?? - alex
GPIO_HOME_START = 16        # pin 36 → ESP32 GPIO  4 : start pulse
GPIO_STOP       = 20        # pin 38 → ESP32 GPIO  5 : stop pulse
GPIO_HOME_DONE  = 13        # pin 33 ← ESP32 GPIO 18 : HIGH while a Simulink run is open (input)

PULSE_MS        = 200       # GPIO pulse duration in milliseconds
HOMING_TIMEOUT_S = 60      # max seconds to wait for GPIO_HOME_DONE (homing + hanging reference, ~15 s nominal)

# Simulink process name to watch for (updated dynamically when experiment launches)
SIMULINK_PROCESS_NAME = ""  # empty until first experiment launched

# Model and params paths
MODELS_DIR  = "/home/owlsley/picontrol/models/MATLAB_ws/R2025b"
PARAMS_FILE = "/home/owlsley/picontrol/params/params.json"

# Polling interval for Simulink process watch
POLL_INTERVAL_S = 1.0

# MQTT
MQTT_BROKER            = "sciencelabtoyou.com"
MQTT_PORT              = 1885
MQTT_CMD               = "pendulum/cmd"
MQTT_STATUS            = "pendulum/status"
MQTT_TELEMETRY         = "raspi/to_django"   # same topic as the Simulink models' telemetry

# =============================================================================
# Logging
# =============================================================================
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [DAC DAEMON] %(levelname)s: %(message)s",
    handlers=[logging.StreamHandler(sys.stdout)]
)
log = logging.getLogger(__name__)

# =============================================================================
# Shared state — accessed by both main thread and MQTT thread
# =============================================================================
_bus            = None   # smbus2.SMBus — set in run_daemon()
_gpio_handle    = None   # lgpio handle — set in run_daemon()
_mqtt_client    = None   # paho client  — set in setup_mqtt()
_current_exp    = None   # currently running experiment name (no .elf)
_model_process  = None   # subprocess.Popen handle for running model
_dac_present    = False  # MCP4725 answered on I2C — set by dac_probe()
_esp            = None   # esp32_usb.Esp32Usb — set in esp_open() when the ESP32's USB is plugged in

# Start/stop coordination (2026-11-30). A start used to run inside the MQTT callback and
# block it for the whole homing wait (up to 60 s), so a Stop pressed meanwhile sat in the
# queue and only ran after the model had launched. Now a start runs in its own thread and
# every command bumps _cmd_gen: a launch that sees the counter change gives up (Stop wins).
_cmd_gen        = 0
_gen_lock       = threading.Lock()   # guards _cmd_gen
_launch_lock    = threading.Lock()   # one launch at a time
_proc_lock      = threading.RLock()  # guards _model_process / _current_exp / SIMULINK_PROCESS_NAME

def _bump_gen() -> int:
    global _cmd_gen
    with _gen_lock:
        _cmd_gen += 1
        return _cmd_gen

def _superseded(gen: int) -> bool:
    with _gen_lock:
        return gen != _cmd_gen

# =============================================================================
# MCP4725 DAC helpers
# =============================================================================

def voltage_to_dac(volts: float) -> int:
    """Convert voltage to 12-bit DAC value using measured Vref."""
    raw = int((volts / VREF) * 4096)
    return max(0, min(4095, raw))

def dac_probe() -> bool:
    """Check once whether the MCP4725 answers. The single-board rig has none:
    the motor command goes over UART, so DAC writes are then skipped."""
    global _dac_present
    try:
        _bus.read_byte(MCP4725_ADDR)
        _dac_present = True
        log.info(f"MCP4725 found at 0x{MCP4725_ADDR:02x}")
    except Exception:
        _dac_present = False
        log.info("MCP4725 not found: DAC writes skipped (motor command goes over UART)")
    return _dac_present

def dac_write(volts: float):
    """Write voltage to MCP4725. Fast write mode (no EEPROM). No-op without a DAC."""
    if not _dac_present:
        return
    val = voltage_to_dac(volts)
    upper = (val >> 4) & 0xFF
    lower = (val & 0x0F) << 4
    try:
        _bus.write_i2c_block_data(MCP4725_ADDR, 0x40, [upper, lower])
        log.info(f"DAC set to {volts:.3f}V (raw={val})")
    except Exception as e:
        log.error(f"DAC write failed: {e}")

def dac_set_neutral():
    """Set DAC to motor neutral (2.5V)."""
    dac_write(NEUTRAL_VOLTAGE)

# =============================================================================
# GPIO helpers
# =============================================================================

def gpio_pulse(pin: int, duration_ms: int = PULSE_MS):
    """Pulse a GPIO pin HIGH for duration_ms then back LOW."""
    try:
        lgpio.gpio_write(_gpio_handle, pin, 1)
        time.sleep(duration_ms / 1000.0)
        lgpio.gpio_write(_gpio_handle, pin, 0)
        log.info(f"GPIO {pin} pulsed HIGH for {duration_ms}ms")
    except Exception as e:
        log.error(f"GPIO pulse failed on pin {pin}: {e}")

def gpio_setup(handle):
    """Configure output pins, drive LOW initially.
    Claims the ESP32 start/stop pulse pins and the ready (homing done) input."""
    for pin in [GPIO_HOME_START, GPIO_STOP]:
        lgpio.gpio_claim_output(handle, pin, 0)
    lgpio.gpio_claim_input(handle, GPIO_HOME_DONE)
    log.info(f"GPIO pins configured (HOME_START={GPIO_HOME_START}, STOP={GPIO_STOP}, "
             f"HOME_DONE={GPIO_HOME_DONE} input)")

# =============================================================================
# MQTT helpers
# =============================================================================

def mqtt_publish(payload: str):
    """Publish a status message to pendulum/status."""
    if _mqtt_client is not None:
        try:
            _mqtt_client.publish(MQTT_STATUS, payload, qos=1, retain=True)
            log.info(f"MQTT published → {MQTT_STATUS}: {payload}")
        except Exception as e:
            log.error(f"MQTT publish failed: {e}")

def mqtt_publish_telemetry(payload: str):
    """Publish one telemetry reading (firmware experiments) to raspi/to_django."""
    if _mqtt_client is not None:
        try:
            _mqtt_client.publish(MQTT_TELEMETRY, payload, qos=0)
        except Exception as e:
            log.error(f"MQTT telemetry publish failed: {e}")

# =============================================================================
# Experiment management
# =============================================================================

def write_params(params: dict):
    """Write experiment parameters to params.json for Simulink to read."""
    try:
        os.makedirs(os.path.dirname(PARAMS_FILE), exist_ok=True)
        with open(PARAMS_FILE, "w") as f:
            json.dump(params, f, indent=2)
        log.info(f"Params written to {PARAMS_FILE}: {params}")
    except Exception as e:
        log.error(f"Failed to write params: {e}")

def launch_experiment(exp_name: str, params: dict, gen: int):
    """Stop any running model, home cart, wait for homing complete signal,
    write params, launch new experiment. Gives up as soon as a newer command
    (Stop, or another Start) arrives: _superseded(gen)."""
    global _current_exp, _model_process, SIMULINK_PROCESS_NAME

    # Stop any currently running model first
    stop_experiment()
    if _superseded(gen):
        return

    elf_path = os.path.join(MODELS_DIR, f"{exp_name}.elf")
    if not os.path.isfile(elf_path):
        log.error(f"Model not found: {elf_path}")
        mqtt_publish(f"error:model_not_found:{exp_name}")
        return

    # Log everything the ESP32 prints over USB during this run (homing, 500 Hz "D" lines, the
    # reason it ends a run) to ~/picontrol/logs/<time>_Sim_<exp>.log. Only firmware runs were logged.
    if _esp is not None:
        _esp._open_log(f"Sim_{exp_name}")

    # Trigger homing on ESP32 #2
    log.info("Triggering homing before experiment launch...")
    mqtt_publish("homing")
    gpio_pulse(GPIO_HOME_START)

    # Wait for homing complete signal on GPIO_HOME_DONE with timeout
    log.info(f"Waiting for homing complete signal (timeout={HOMING_TIMEOUT_S}s)...")
    start_time = time.time()
    homing_ok = False
    while time.time() - start_time < HOMING_TIMEOUT_S:
        if _superseded(gen):
            log.info(f"Launch of {exp_name} cancelled during homing (newer command)")
            return
        if lgpio.gpio_read(_gpio_handle, GPIO_HOME_DONE) == 1:
            homing_ok = True
            log.info(f"Homing complete signal received on GPIO {GPIO_HOME_DONE}")
            break
        time.sleep(0.1)

    if not homing_ok:
        log.error("Homing timed out — experiment not launched; stopping the ESP32")
        gpio_pulse(GPIO_STOP)   # otherwise it opens a Simulink run with no model
        mqtt_publish("error:homing_timeout")
        return

    # Write parameters for Simulink to read at startup
    write_params(params)

    # Launch model as sudo. Checked again under the lock so a Stop that lands
    # right now either prevents the launch or kills the new process.
    with _proc_lock:
        if _superseded(gen):
            log.info(f"Launch of {exp_name} cancelled after homing (newer command)")
            return
        try:
            _model_process = subprocess.Popen(
                ["sudo", elf_path],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL
            )
            _current_exp = exp_name
            SIMULINK_PROCESS_NAME = f"{exp_name}.elf"
            log.info(f"Launched experiment: {exp_name} (PID {_model_process.pid})")
            mqtt_publish(f"running:{exp_name}")
        except Exception as e:
            log.error(f"Failed to launch {elf_path}: {e}")
            mqtt_publish(f"error:launch_failed:{exp_name}")

def esp_open():
    """Open the ESP32's USB port, if it is plugged in, for firmware experiments."""
    global _esp
    port = esp32_usb.find_port()
    if port is None:
        log.warning("ESP32 USB port not found: firmware experiments unavailable")
        return
    try:
        _esp = esp32_usb.Esp32Usb(esp32_usb.open_serial(port), mqtt_publish_telemetry, mqtt_publish)
        _esp.start_reader()
        log.info(f"ESP32 USB port open: {port}")
    except Exception as e:
        log.error(f"Failed to open ESP32 USB port {port}: {e}")
        _esp = None

def launch_firmware_experiment(exp_name: str, gen: int):
    """Run a website experiment on the ESP32's own firmware (see esp32_usb.py)."""
    stop_experiment()
    if _superseded(gen):
        return
    if _esp is None:
        log.error(f"{exp_name} runs on the ESP32 firmware, but its USB port is not open")
        mqtt_publish("error:esp32_usb_missing")
        return
    if _esp.start(exp_name):
        if _superseded(gen):   # Stop arrived while the ESP32 was still answering
            _esp.stop_session(reason="stopped during start")
            return
        log.info(f"Firmware experiment started: {exp_name} "
                 f"({esp32_usb.FIRMWARE_EXPERIMENTS[exp_name]}, {esp32_usb.RUN_S:.0f} s)")
    else:
        mqtt_publish(f"error:launch_failed:{exp_name}")

def stop_experiment():
    """Kill running model process, set DAC neutral.
    NOTE: GPIO_STOP is NOT pulsed here — ESP32 #2 stop is only for explicit
    stop commands, not for model handoff during experiment launch."""
    global _current_exp, _model_process, SIMULINK_PROCESS_NAME

    if _esp is not None and _esp.running:
        _esp.stop_session(reason="stopped by the Pi")

    with _proc_lock:
        if _model_process is not None:
            try:
                subprocess.run(["sudo", "kill", str(_model_process.pid)],
                               capture_output=True)
                _model_process.wait(timeout=3)
                log.info(f"Stopped experiment: {_current_exp}")
            except Exception as e:
                # used to give up here and forget the model while it kept running
                log.error(f"Model did not exit on SIGTERM ({e}); killing it")
                subprocess.run(["sudo", "kill", "-9", str(_model_process.pid)], capture_output=True)
            finally:
                _model_process        = None
                _current_exp          = None
                SIMULINK_PROCESS_NAME = ""
        # Any model still running from this directory (e.g. one the daemon lost track of
        # across a restart) is killed too: only one experiment may drive the cart.
        try:
            left = subprocess.run(["pgrep", "-f", f"^{MODELS_DIR}/.*\\.elf"], capture_output=True, text=True).stdout.split()
            if left:
                log.warning(f"Killing leftover model process(es): {' '.join(left)}")
                subprocess.run(["sudo", "pkill", "-9", "-f", f"^{MODELS_DIR}/.*\\.elf"], capture_output=True)
        except Exception as e:
            log.error(f"Leftover-model check failed: {e}")

    dac_set_neutral()
    mqtt_publish("stopped")

def trigger_stop():
    """Stop running experiment, set DAC neutral, pulse GPIO_STOP to stop ESP32 #2."""
    log.info("Stop triggered via MQTT")
    stop_experiment()
    gpio_pulse(GPIO_STOP)  # only pulse ESP32 #2 on explicit stop command

def start_async(exp: str, params: dict):
    """Run a start in its own thread so the MQTT callback returns at once and a
    Stop is handled immediately, even while the cart is still homing."""
    gen = _bump_gen()
    def run():
        with _launch_lock:            # an older launch finishes giving up first
            if _superseded(gen):
                return
            try:
                if exp in esp32_usb.FIRMWARE_EXPERIMENTS:
                    launch_firmware_experiment(exp, gen)
                else:
                    launch_experiment(exp, params, gen)
            except Exception as e:
                log.error(f"Launch of {exp} failed: {e}")
    t = threading.Thread(target=run, name=f"start-{exp}", daemon=True)
    t.start()
    return t

def trigger_homing_start():
    """Pulse GPIO_HOME_START to tell ESP32 #2 to begin homing."""
    log.info("Homing start triggered via MQTT")
    mqtt_publish("homing")
    gpio_pulse(GPIO_HOME_START)

# =============================================================================
# MQTT callbacks
# =============================================================================

def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code == 0:
        log.info(f"MQTT connected to {MQTT_BROKER}:{MQTT_PORT}")
        client.subscribe(MQTT_CMD, qos=1)
        log.info(f"Subscribed to {MQTT_CMD}")
        mqtt_publish("online")
    else:
        log.error(f"MQTT connection failed: reason code {reason_code}")

def on_disconnect(client, userdata, flags, reason_code, properties):
    log.warning(f"MQTT disconnected (reason={reason_code}) — will reconnect automatically")

def on_message(client, userdata, msg):
    """Handle incoming commands on pendulum/cmd.

    Supported formats:
      Plain string : "home"
      JSON         : {"command": "sta", "experiment": "ModelName", "key": {...}}
      JSON         : {"command": "sto"}
    """
    try:
        raw = msg.payload.decode("utf-8").strip()
        log.info(f"MQTT received ← {msg.topic}: {raw}")

        # Try JSON first
        try:
            data = json.loads(raw)
            cmd = data.get("command", "").lower()

            if cmd == "sta":
                exp    = data.get("experiment", "")
                params = data.get("parameters", {})
                if not exp:
                    log.error("sta command missing 'experiment' field")
                    return
                start_async(exp, params)

            elif cmd == "sto":
                _bump_gen()          # cancels a launch that is still homing
                trigger_stop()

            elif cmd == "home":
                trigger_homing_start()

            else:
                log.warning(f"Unknown JSON command: {cmd}")

        except json.JSONDecodeError:
            # Fall back to plain string commands
            plain = raw.lower()
            if plain == "home":
                trigger_homing_start()
            elif plain == "sto":
                _bump_gen()
                trigger_stop()
            else:
                log.warning(f"Unknown plain command: {plain}")

    except Exception as e:
        log.error(f"MQTT message handler error: {e}")

# =============================================================================
# MQTT setup — loop_start() runs network loop in background thread
# =============================================================================

def setup_mqtt() -> mqtt.Client:
    """Create and connect MQTT client with background network loop."""
    global _mqtt_client

    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id="pi_dac_daemon"
    )

    # Last will — published by broker if daemon disconnects unexpectedly
    client.will_set(MQTT_STATUS, payload="offline", qos=1, retain=True)

    client.on_connect    = on_connect
    client.on_disconnect = on_disconnect
    client.on_message    = on_message

    try:
        client.connect(MQTT_BROKER, MQTT_PORT, keepalive=60)
    except Exception as e:
        log.error(f"MQTT initial connect failed: {e} — will retry in background")

    # Background thread handles network I/O and auto-reconnect
    client.loop_start()

    _mqtt_client = client
    return client

# =============================================================================
# Simulink process detection
# =============================================================================

def run_closed() -> bool:
    """True when the ESP32 reports no open Simulink run (GPIO_HOME_DONE low)."""
    try:
        return lgpio.gpio_read(_gpio_handle, GPIO_HOME_DONE) == 0
    except Exception as e:
        log.error(f"GPIO read failed: {e}")
        return False

def simulink_is_running() -> bool:
    """Return True if the current experiment .elf process is running."""
    if not SIMULINK_PROCESS_NAME:
        return False
    try:
        result = subprocess.run(
            ["pgrep", "-f", SIMULINK_PROCESS_NAME],
            capture_output=True,
            text=True
        )
        return result.returncode == 0
    except Exception as e:
        log.error(f"Process check failed: {e}")
        return False

# =============================================================================
# Main daemon logic
# =============================================================================

def run_daemon():
    global _bus, _gpio_handle

    log.info("=== Pi DAC Daemon v2.0 starting ===")

    # --- Open I2C bus ---
    try:
        _bus = smbus2.SMBus(I2C_BUS)
        log.info(f"I2C bus {I2C_BUS} opened")
    except Exception as e:
        log.warning(f"Failed to open I2C bus: {e} (running without the DAC)")
        _bus = None

    # --- Open GPIO chip ---
    try:
        _gpio_handle = lgpio.gpiochip_open(GPIO_CHIP)
        log.info(f"GPIO chip {GPIO_CHIP} opened")
    except Exception as e:
        log.error(f"Failed to open GPIO chip {GPIO_CHIP}: {e}")
        sys.exit(1)

    # --- Configure GPIO pins ---
    gpio_setup(_gpio_handle)

    # --- Set DAC to neutral immediately at power-up (if fitted) ---
    if dac_probe():
        log.info("Power-up: setting DAC to neutral (2.5V)")
        dac_set_neutral()

    # --- Start MQTT background thread ---
    mqtt_client = setup_mqtt()

    # --- ESP32 USB port, for firmware experiments ---
    esp_open()

    # --- State tracking ---
    simulink_was_running = False
    run_closed_polls = 0

    log.info("Daemon running. Monitoring Simulink process and MQTT commands...")

    try:
        while True:
            simulink_running = simulink_is_running()

            if simulink_running and not simulink_was_running:
                log.info(f"Experiment running: {_current_exp} — DAC handed off")
                simulink_was_running = True
                run_closed_polls = 0

            # The ESP32 drops GPIO_HOME_DONE when it ends the Simulink run itself (soft limit,
            # speed trip, limit switch, its STOP button). The model can't tell: it kept running
            # on the last packet and the website showed frozen data until StopTime. End it here.
            if simulink_running:
                run_closed_polls = run_closed_polls + 1 if run_closed() else 0
                if run_closed_polls >= 2:
                    log.warning(f"ESP32 closed the Simulink run; stopping {_current_exp} "
                                "(reason in the ESP32 log, ~/picontrol/logs/*_Sim_*.log)")
                    stop_experiment()
                    run_closed_polls = 0
                    simulink_running = simulink_is_running()

            elif not simulink_running and simulink_was_running:
                log.info(f"Experiment stopped/crashed: {_current_exp} — reclaiming DAC")
                dac_set_neutral()
                mqtt_publish("stopped")
                simulink_was_running = False

            time.sleep(POLL_INTERVAL_S)

    except KeyboardInterrupt:
        log.info("Keyboard interrupt received — shutting down")

    finally:
        # --- Clean shutdown ---
        log.info("Shutdown: setting DAC to neutral and releasing GPIO")
        if _esp is not None:
            _esp.close()
        mqtt_publish("offline")
        mqtt_client.loop_stop()
        mqtt_client.disconnect()
        dac_set_neutral()
        for pin in [GPIO_HOME_START, GPIO_STOP]:
            lgpio.gpio_write(_gpio_handle, pin, 0)
        lgpio.gpiochip_close(_gpio_handle)
        if _bus is not None:
            _bus.close()
        log.info("=== Pi DAC Daemon stopped ===")

# =============================================================================
# Entry point
# =============================================================================

if __name__ == "__main__":
    run_daemon()

