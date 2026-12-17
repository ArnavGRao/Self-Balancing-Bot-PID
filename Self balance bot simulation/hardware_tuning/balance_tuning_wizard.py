from datetime import datetime
import json
import os
import socket
import sys
import threading
import time

# Replace with your ESP32's Bluetooth MAC address
ESP32_MAC = "6C:C8:40:06:41:52"
PORT = 1
CONNECT_TIMEOUT_S = 10.0
CONFIG_FILE = "tuning_params.json"
DIAG_LOG_FILE = "pid_diagnostic_log.txt"
GAZEBO_LOG_DIR = "gazebo_logs"

DEFAULT_PARAMS = {
    "TP": 0.0,    # target_pitch
    "DBL": 80,    # left start deadband (breaks static friction)
    "DBR": 80,    # right start deadband
    "DBLR": 80,   # left run deadband (keeps a turning wheel moving)
    "DBRR": 80,   # right run deadband
    "PMAX": 140,  # PWM duty cap (3S current protection)
    "KP": 12.0,   # Kp_pitch (positive: positive effort reduces pitch)
    "KD": 0.5,    # Kd_pitch (multiplies gyro rate in deg/s)
    "KI": 0.0,    # Ki_pitch (keep 0 until PD balances)
    "KV": 0.0,    # Kv_speed (lean-back deg per average encoder pulses/50 ms)
    "KIS": 0.0,   # Ki_speed (target_pitch auto-trim rate)
    "KPY": 0.0,   # Kp_yaw (effort per deg/s of gyro Z)
    "KIY": 0.0,   # Ki_yaw (effort per deg of heading)
}
INT_PARAMS = ("DBL", "DBR", "DBLR", "DBRR", "PMAX")
# Start / run deadband keys for each wheel
DEADBAND_KEYS = {"L": ("DBL", "DBLR"), "R": ("DBR", "DBRR")}

# Starting point when the speed loop is first enabled
SPEED_LOOP_START = {"KV": 0.10, "KIS": 0.05}

CSV_HEADER = (
    "t_ms,i2c_fails,raw_ax,raw_ay,raw_az,raw_gx,raw_gy,raw_gz,"
    "accel_pitch,gyro_rate,pitch_angle,pitch_err,"
    "P_term,I_term,D_term,balance_eff,"
    "slew_L,slew_R,signed_pwm_L,signed_pwm_R,"
    "enc_speed,speed_L,speed_R,enc_delta_L,enc_delta_R,"
    "yaw_rate,heading_deg,yaw_corr,tp_cmd,tp_trim,"
    "armed,tripped"
)


class BalanceTuningWizard:
    def __init__(self, mac, port):
        self.mac = mac
        self.port = port
        self.sock = None
        self.rx_buffer = ""
        self.params = self.load_params_from_disk()
        self.session_counter = self._get_next_session_id()
        self.logging_active = False
        self.current_session_rows = []
        self.current_session_events = []

    def _get_next_session_id(self):
        if not os.path.exists(DIAG_LOG_FILE):
            return 1
        count = 1
        try:
            with open(DIAG_LOG_FILE, "r") as f:
                for line in f:
                    if line.startswith("=== SESSION #"):
                        count += 1
        except Exception:
            pass
        return count

    # ==========================================
    # FILE PERSISTENCE & MANUAL ENTRY
    # ==========================================
    def load_params_from_disk(self):
        if os.path.exists(CONFIG_FILE):
            try:
                with open(CONFIG_FILE, "r") as f:
                    data = json.load(f)
                    print(f"[*] Loaded saved parameters from '{CONFIG_FILE}'.")
                    merged = DEFAULT_PARAMS.copy()
                    merged.update(data)
                    return merged
            except Exception as e:
                print(f"[!] Could not load {CONFIG_FILE}: {e}")
        return DEFAULT_PARAMS.copy()

    def save_params_to_disk(self):
        try:
            with open(CONFIG_FILE, "w") as f:
                json.dump(self.params, f, indent=4)
        except Exception as e:
            print(f"[!] Error saving to {CONFIG_FILE}: {e}")

    def edit_params_manually(self):
        print("\n--- MANUAL PARAMETER CONFIGURATION ---")
        print("Press [ENTER] on any field to keep its current value.\n")
        for key in DEFAULT_PARAMS:
            cur_val = self.params[key]
            val_input = input(f"  {key:<4} (Current: {cur_val}): ").strip()
            if val_input:
                try:
                    if key in INT_PARAMS:
                        self.params[key] = int(val_input)
                    else:
                        self.params[key] = round(float(val_input), 3)
                except ValueError:
                    print(f"  [!] Invalid number. Kept {cur_val}")
        self.save_params_to_disk()
        print("\n[+] Parameters updated.")
        self.sync_all_params_to_esp32()

    def print_current_params(self):
        print("\n--- CURRENT PARAMETERS ---")
        print(f"  Target Pitch (TP)  : {self.params['TP']:.2f} deg")
        print(f"  Left DB start/run  : {self.params['DBL']} / {self.params['DBLR']} PWM")
        print(f"  Right DB start/run : {self.params['DBR']} / {self.params['DBRR']} PWM")
        print(f"  PWM cap (PMAX)     : {self.params['PMAX']}")
        print(f"  Pitch Kp (KP)      : {self.params['KP']:.2f}")
        print(f"  Pitch Kd (KD)      : {self.params['KD']:.2f}")
        print(f"  Pitch Ki (KI)      : {self.params['KI']:.2f}")
        print(f"  Speed Kv (KV)      : {self.params['KV']:.3f}")
        print(f"  Speed Ki (KIS)     : {self.params['KIS']:.3f}")
        print(f"  Yaw Kp (KPY)       : {self.params['KPY']:.2f}")
        print(f"  Yaw Ki (KIY)       : {self.params['KIY']:.3f}")
        print("-" * 28)

    # ==========================================
    # BLUETOOTH CONNECTION & SYNC
    # ==========================================
    def connect(self):
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

        print(f"[*] Connecting to {self.mac} on RFCOMM channel {self.port}...")
        while True:
            try:
                self.sock = socket.socket(
                    socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM
                )
                # Windows RFCOMM connects often take longer than 3 s
                self.sock.settimeout(CONNECT_TIMEOUT_S)
                self.sock.connect((self.mac, self.port))
                self.sock.settimeout(3.0)
                print("[+] Connected successfully.")
                self.rx_buffer = ""
                ack = self.send_cmd("DISARM")
                if not ack:
                    print("[!] Connected but no reply to DISARM. Check the USB serial "
                          "monitor: the ESP32 may still be in setup or rebooting.")
                self.sync_all_params_to_esp32()
                break
            except Exception as e:
                print(f"[!] Connection failed ({type(e).__name__}): {e}")
                print("    Check: ESP32 powered and not brownout-looping, paired in "
                      "Windows Bluetooth settings, no other app holding the port, MAC correct.")
                retry = input("Retry connection? [Y/n]: ").strip().lower()
                if retry == "n":
                    sys.exit(1)
                time.sleep(1.0)

    def send_cmd(self, cmd):
        try:
            self.sock.sendall((cmd + "\n").encode("utf-8"))
            return self.read_line()
        except (socket.error, BrokenPipeError):
            print("\n[!] Connection lost! Attempting to reconnect...")
            self.connect()
            self.sock.sendall((cmd + "\n").encode("utf-8"))
            return self.read_line()

    def read_line(self):
        try:
            while "\n" not in self.rx_buffer:
                chunk = self.sock.recv(1024).decode("utf-8", errors="ignore")
                if not chunk:
                    break
                self.rx_buffer += chunk
            if "\n" in self.rx_buffer:
                line, self.rx_buffer = self.rx_buffer.split("\n", 1)
                return line.strip()
        except socket.timeout:
            return ""
        return ""

    def send_raw(self, cmd):
        self.sock.sendall((cmd + "\n").encode("utf-8"))

    def wait_for_line(self, prefix, timeout_s):
        # Long-running firmware routines reply only when finished
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            line = self.read_line()
            if line.startswith(prefix):
                return line
        return ""

    def get_info(self):
        self.clear_rx_buffer()
        self.send_raw("GET_INFO")
        resp = self.wait_for_line("INFO:", 5.0)
        if resp:
            parts = resp[5:].split(",")
            if len(parts) == 5:
                return {
                    "enc_side": parts[0],
                    "pwm_max": int(parts[1]),
                    "gyro_off_x": float(parts[2]),
                    "gyro_off_z": float(parts[3]),
                    "still": bool(int(parts[4])),
                }
        return None

    def clear_rx_buffer(self):
        self.sock.setblocking(False)
        try:
            while self.sock.recv(1024):
                pass
        except BlockingIOError:
            pass
        self.sock.settimeout(3.0)
        self.rx_buffer = ""

    def sync_all_params_to_esp32(self):
        if not self.sock:
            return
        print("[*] Synchronizing parameters with ESP32...")
        for key, val in self.params.items():
            self.send_cmd(f"SET:{key}:{val}")
        print("[+] ESP32 synchronized.")

    def set_param(self, key, value):
        if key in INT_PARAMS:
            self.params[key] = int(round(value))
        else:
            self.params[key] = round(float(value), 3)
        self.save_params_to_disk()
        resp = self.send_cmd(f"SET:{key}:{self.params[key]}")
        return resp

    def adjust_pitch_gain(self, key, delta, minimum=0.0):
        # Nudge a pitch gain's magnitude while keeping the sign shared by the PID
        sign = -1.0 if self.params["KP"] < 0 else 1.0
        magnitude = max(minimum, abs(float(self.params[key])) + delta)
        return self.set_param(key, sign * magnitude)

    def get_state(self):
        self.clear_rx_buffer()
        resp = self.send_cmd("GET_STATE")
        while resp and not resp.startswith("STATE:"):
            resp = self.read_line()
        if resp.startswith("STATE:"):
            parts = resp[6:].split(",")
            if len(parts) == 6:
                return {
                    "pitch": float(parts[0]),
                    "wheel_speed": float(parts[1]),
                    "yaw_rate": float(parts[2]),
                    "tp_trim": float(parts[3]),
                    "tripped": bool(int(parts[4])),
                    "armed": bool(int(parts[5])),
                }
        return None

    # ==========================================
    # BACKGROUND DIAGNOSTIC STREAM LOGGER
    # ==========================================
    def _telemetry_reader_worker(self):
        self.sock.settimeout(0.1)
        while self.logging_active:
            try:
                chunk = self.sock.recv(1024).decode("utf-8", errors="ignore")
                if chunk:
                    self.rx_buffer += chunk
                    while "\n" in self.rx_buffer:
                        line, self.rx_buffer = self.rx_buffer.split("\n", 1)
                        line = line.strip()
                        if line.startswith("LOG:"):
                            self.current_session_rows.append(line[4:])
                        elif line.startswith("EVENT:"):
                            self.current_session_events.append(line)
                            print(f"\n[ESP32 EVENT] {line}")
            except socket.timeout:
                continue
            except Exception as e:
                self.current_session_events.append(f"SOCKET_ERR:{e}")
                break
        self.sock.settimeout(3.0)

    def write_diagnostic_session(self, stage_name, user_observation):
        now = datetime.now()
        timestamp = now.strftime("%Y-%m-%d %H:%M:%S")
        file_ts = now.strftime("%Y%m%d_%H%M%S")
        session_id = self.session_counter

        try:
            with open(DIAG_LOG_FILE, "a") as f:
                f.write("=" * 80 + "\n")
                f.write(f"=== SESSION #{session_id} | {timestamp} | STAGE: {stage_name} ===\n")
                f.write(
                    "ACTIVE_PARAMS: "
                    + ", ".join(f"{k}={self.params[k]}" for k in DEFAULT_PARAMS)
                    + "\n"
                )
                f.write(f"USER_OBSERVATION: {user_observation}\n")
                if self.current_session_events:
                    f.write(f"EVENTS: {'; '.join(self.current_session_events)}\n")
                f.write(f"SAMPLES_COLLECTED: {len(self.current_session_rows)}\n")
                f.write("-" * 80 + "\n")
                f.write(CSV_HEADER + "\n")
                for row in self.current_session_rows:
                    f.write(row + "\n")
                f.write(f"=== END OF SESSION #{session_id} ===\n\n")

            os.makedirs(GAZEBO_LOG_DIR, exist_ok=True)
            base_name = f"session_{session_id:03d}_{stage_name}_{file_ts}"
            csv_path = os.path.join(GAZEBO_LOG_DIR, f"{base_name}.csv")
            meta_path = os.path.join(GAZEBO_LOG_DIR, f"{base_name}_meta.json")

            with open(csv_path, "w") as cf:
                cf.write(CSV_HEADER + "\n")
                for row in self.current_session_rows:
                    cf.write(row + "\n")

            with open(meta_path, "w") as mf:
                json.dump(
                    {
                        "session_id": session_id,
                        "timestamp": timestamp,
                        "stage": stage_name,
                        "observation": user_observation,
                        "events": self.current_session_events,
                        "samples": len(self.current_session_rows),
                        "params": self.params,
                    },
                    mf,
                    indent=2,
                )

            print(
                f"[+] Logged {len(self.current_session_rows)} diagnostic rows to "
                f"'{DIAG_LOG_FILE}' and '{csv_path}' (Session #{session_id})."
            )
            self.session_counter += 1
        except Exception as e:
            print(f"[!] Failed to write diagnostic log: {e}")

    def run_active_test_window(self, label, arm_motors=True):
        print(f"\n--- {'ACTIVE' if arm_motors else 'PASSIVE'} LOG: {label} ---")
        prompt = (
            "Hold robot upright on floor, then press [ENTER] to ARM motors..."
            if arm_motors
            else "Position robot for passive/free-fall test, then press [ENTER] to start logging..."
        )
        input(prompt)

        self.clear_rx_buffer()
        self.current_session_rows = []
        self.current_session_events = []

        self.send_cmd("ARM" if arm_motors else "LOG_START")
        self.logging_active = True
        reader_thread = threading.Thread(target=self._telemetry_reader_worker, daemon=True)
        reader_thread.start()

        mode_str = "MOTORS ARMED" if arm_motors else "MOTORS DISARMED (PASSIVE)"
        print(f">>> {mode_str} (Recording 20Hz Gazebo SysID Telemetry) <<<")
        input("Press [ENTER] at any time to stop recording...")

        self.logging_active = False
        reader_thread.join(timeout=0.5)

        self.send_cmd("DISARM" if arm_motors else "LOG_STOP")
        state = self.get_state()
        print(">>> RECORDING STOPPED (MOTORS SAFE) <<<")
        if arm_motors and state and state["tripped"]:
            print("[!] Hardware cutoff triggered during test (Tip-over or Stall).")
        return state

    def record_gazebo_dataset(self, arm_motors):
        kind = "ARMED_BALANCE" if arm_motors else "PASSIVE_SYSID"
        self.run_active_test_window(kind, arm_motors=arm_motors)
        obs = input("Optional note about this run (e.g. 'drop from 10 deg' or 'nudge test'): ").strip()
        if not obs:
            obs = kind
        self.write_diagnostic_session(kind, obs)

    # ==========================================
    # TUNING STAGES
    # ==========================================
    def tune_target_pitch(self):
        print("\n========================================================")
        print("STAGE 1: MECHANICAL BALANCE POINT (target_pitch)")
        print("========================================================")
        print("Hold the robot with two fingers at the exact balance angle.")
        input("When steady, press [ENTER] to sample angle...")

        samples = []
        for _ in range(10):
            st = self.get_state()
            if st:
                samples.append(st["pitch"])
            time.sleep(0.08)

        if samples:
            avg_pitch = sum(samples) / len(samples)
            self.set_param("TP", avg_pitch)
            print(f"[+] Set target_pitch = {self.params['TP']:.2f} deg.")
        else:
            print("[!] Telemetry timeout. Value unchanged.")

    def set_deadband(self, side, value):
        # Manual tuning sets one deadband, so start and run stay equal
        start_key, run_key = DEADBAND_KEYS[side]
        self.set_param(start_key, max(0, value))
        self.set_param(run_key, max(0, value))

    def tune_deadbands(self):
        print("\n========================================================")
        print("STAGE 2: MOTOR FRICTION DEADBANDS (MANUAL)")
        print("========================================================")
        print("Elevate wheels off the ground.")

        while True:
            print(f"\nDeadbands: Left={self.params['DBL']} | Right={self.params['DBR']}")
            input("Press [ENTER] to pulse wheels for 400ms...")
            self.clear_rx_buffer()
            resp = self.send_cmd(f"TEST_DB:{self.params['DBL']},{self.params['DBR']},400")
            if resp.startswith("DB_RES:"):
                pulses = resp[7:].split(",")
                fmt = lambda p: "no encoder" if p.strip() == "-1" else p.strip()
                print(f"Encoder pulses -> Left: {fmt(pulses[0])} | Right: {fmt(pulses[1])}")

            print("\nObservation:")
            print("  1. Neither wheel moved")
            print("  2. Left did not move, Right moved")
            print("  3. Right did not move, Left moved")
            print("  4. Over-spun / jerked hard")
            print("  5. Both moved smoothly (Done)")
            c = input("Select [1-5]: ").strip()

            if c == "1":
                self.set_deadband("L", self.params["DBL"] + 5)
                self.set_deadband("R", self.params["DBR"] + 5)
            elif c == "2":
                self.set_deadband("L", self.params["DBL"] + 5)
            elif c == "3":
                self.set_deadband("R", self.params["DBR"] + 5)
            elif c == "4":
                self.set_deadband("L", self.params["DBL"] - 5)
                self.set_deadband("R", self.params["DBR"] - 5)
            elif c == "5":
                break

    def run_db_cal(self, side, method):
        # One firmware ramp: returns {"start", "run"} for the worse direction, or None
        self.clear_rx_buffer()
        self.send_raw(f"CAL_DB:{side}:{method}")
        resp = self.wait_for_line("CAL_DB:", 90.0)
        if not resp:
            print(f"[!] No reply from CAL_DB:{side}:{method}")
            return None
        if "ABORTED" in resp or "ERR" in resp:
            print(f"[!] {resp}")
            return None
        parts = resp[7:].split(",")
        if len(parts) != 6:
            print(f"[!] Unexpected reply: {resp}")
            return None
        sf, sr, rf, rr = (int(p) for p in parts[2:])
        print(f"    {side} via {method}: start fwd/rev = {sf}/{sr}, run fwd/rev = {rf}/{rr}")
        if min(sf, sr, rf, rr) < 0:
            print(f"[!] {side} wheel never moved in one direction (PWM up to 200).")
            return None
        return {"start": max(sf, sr), "run": max(rf, rr)}

    def tune_deadbands_auto(self):
        print("\n========================================================")
        print("STAGE 2A: AUTOMATIC PER-WHEEL DEADBANDS (DUAL ENCODERS)")
        print("========================================================")
        info = self.get_info()
        if not info:
            print("[!] No reply to GET_INFO. Is the new firmware flashed?")
            return
        print(f"[*] Encoder mode: {info['enc_side']} (Both Left and Right active)")

        print("\nStep 1/2: LIFT the robot so both wheels spin freely in the air.")
        input("Press [ENTER] to ramp both encoder wheels (~40 s)...")
        lifted_l = self.run_db_cal("L", "ENC")
        lifted_r = self.run_db_cal("R", "ENC") if lifted_l else None

        if not (lifted_l and lifted_r):
            print("[!] Lifted encoder test incomplete; deadbands unchanged.")
            return

        choices = {
            "1": {
                "L": (lifted_l["start"], lifted_l["run"]),
                "R": (lifted_r["start"], lifted_r["run"]),
            }
        }

        print("\nStep 2/2 (Optional): Put the robot on the FLOOR resting on its")
        print("stand/edge with room to pivot to measure deadbands under weight.")
        do_floor = input("Run optional floor encoder test? [y/N]: ").strip().lower()
        if do_floor == "y":
            floor_l = self.run_db_cal("L", "ENC")
            floor_r = self.run_db_cal("R", "ENC") if floor_l else None
            if floor_l and floor_r:
                choices["2"] = {
                    "L": (floor_l["start"], floor_l["run"]),
                    "R": (floor_r["start"], floor_r["run"]),
                }

        print("\nResults (Format: {wheel: (start, run)}):")
        print(f"  [1] Lifted encoder values (recommended): {choices['1']}")
        if "2" in choices:
            print(f"  [2] Floor encoder values (includes wheel load): {choices['2']}")
        print("  [3] Keep current values")
        c = input("Select: ").strip()
        if c in choices:
            for side, (start, run) in choices[c].items():
                start_key, run_key = DEADBAND_KEYS[side]
                self.set_param(start_key, start)
                self.set_param(run_key, min(run, start))
            print("[+] Deadbands applied.")

    def calibrate_gyro(self):
        print("\n========================================================")
        print("STAGE 0: GYRO BIAS CALIBRATION")
        print("========================================================")
        print("Place the robot down so it is completely still (any posture).")
        input("Press [ENTER] to calibrate (~1 s)...")
        self.clear_rx_buffer()
        self.send_raw("CAL_GYRO")
        resp = self.wait_for_line("CAL_GYRO:", 8.0)
        if resp.startswith("CAL_GYRO:OK"):
            off_x, off_z, std = resp[12:].split(",")
            print(f"[+] Gyro offsets X={off_x} Z={off_z} raw (noise {std} dps).")
        elif resp.startswith("CAL_GYRO:MOVING"):
            print(f"[!] Robot was moving (noise {resp[16:]} dps). Offsets unchanged; retry.")
        else:
            print("[!] No reply to CAL_GYRO.")

    def tune_kp(self):
        print("\n========================================================")
        print("STAGE 3: PROPORTIONAL GAIN (Kp_pitch)")
        print("========================================================")
        obs_map = {
            "1": "1 - Drove wrong direction (away from fall)",
            "2": "2 - Weak pushback; dropped easily",
            "3": "3 - Pushed back but still fell over",
            "4": "4 - Violent high-speed shuddering / oscillation",
            "5": "5 - Swings like a pendulum upright (Done)",
        }
        while True:
            self.run_active_test_window(f"STAGE 3 (Kp_pitch = {self.params['KP']:.2f})")
            print("\nObservation:")
            for k, v in obs_map.items():
                print(f"  {v}")
            c = input("Select [1-5]: ").strip()
            self.write_diagnostic_session("STAGE_3_KP", obs_map.get(c, f"Custom ({c})"))

            if c == "1":
                # Flip the whole PID together so P, I and D never fight each other
                for key in ("KP", "KD", "KI"):
                    self.set_param(key, -self.params[key])
            elif c == "2":
                self.adjust_pitch_gain("KP", 3.5)
            elif c == "3":
                self.adjust_pitch_gain("KP", 1.5)
            elif c == "4":
                self.adjust_pitch_gain("KP", -2.0, minimum=1.0)
            elif c == "5":
                break

    def tune_kd(self):
        print("\n========================================================")
        print("STAGE 4: DERIVATIVE DAMPING (Kd_pitch)")
        print("========================================================")
        obs_map = {
            "1": "1 - Still swings back and forth slowly",
            "2": "2 - Bounces when nudged",
            "3": "3 - High-frequency buzzing / vibrating",
            "4": "4 - Damped and upright (Done)",
        }
        while True:
            self.run_active_test_window(f"STAGE 4 (Kd_pitch = {self.params['KD']:.2f})")
            print("\nObservation:")
            for k, v in obs_map.items():
                print(f"  {v}")
            c = input("Select [1-4]: ").strip()
            self.write_diagnostic_session("STAGE_4_KD", obs_map.get(c, f"Custom ({c})"))

            if c == "1":
                self.adjust_pitch_gain("KD", 0.25)
            elif c == "2":
                self.adjust_pitch_gain("KD", 0.10)
            elif c == "3":
                self.adjust_pitch_gain("KD", -0.15)
            elif c == "4":
                break

    def tune_ki_and_trim(self):
        print("\n========================================================")
        print("STAGE 5: INTEGRAL GAIN (Ki_pitch) & TRIM (target_pitch)")
        print("========================================================")
        obs_map = {
            "1": "1 - Constantly drifts forward",
            "2": "2 - Constantly drifts backward",
            "3": "3 - Sluggish to return upright",
            "4": "4 - Surging back and forth",
            "5": "5 - Balances in place (Done)",
        }
        while True:
            self.run_active_test_window(
                f"STAGE 5 (TP = {self.params['TP']:.2f} | Ki = {self.params['KI']:.2f})"
            )
            print("\nObservation:")
            for k, v in obs_map.items():
                print(f"  {v}")
            c = input("Select [1-5]: ").strip()
            self.write_diagnostic_session("STAGE_5_KI_TP", obs_map.get(c, f"Custom ({c})"))

            if c == "1":
                self.set_param("TP", self.params["TP"] - 0.3)
            elif c == "2":
                self.set_param("TP", self.params["TP"] + 0.3)
            elif c == "3":
                self.adjust_pitch_gain("KI", 0.4)
            elif c == "4":
                self.adjust_pitch_gain("KI", -0.3)
            elif c == "5":
                break

    def tune_speed_loop(self):
        print("\n========================================================")
        print("STAGE 5A: SPEED LOOP & AUTOMATIC BALANCE POINT")
        print("========================================================")
        print("The averaged signed speed of both encoder wheels leans the robot")
        print("against drift (KV) and learns the true balance point (KIS).")
        print("The learned trim is folded into TP after every run.")
        for key, start in SPEED_LOOP_START.items():
            if self.params[key] == 0:
                self.set_param(key, start)
        obs_map = {
            "1": "1 - Still drifts / runs away in one direction",
            "2": "2 - Slow surging back and forth",
            "3": "3 - Runs away faster than before (sign wrong)",
            "4": "4 - Holds position (Done)",
        }
        while True:
            state = self.run_active_test_window(
                f"STAGE 5A (KV = {self.params['KV']:.3f} | KIS = {self.params['KIS']:.3f})"
            )
            if state:
                trim = state["tp_trim"]
                self.set_param("TP", self.params["TP"] + trim)
                print(f"[+] Learned trim {trim:+.2f} deg folded in: TP = {self.params['TP']:.2f}")

            print("\nObservation:")
            for k, v in obs_map.items():
                print(f"  {v}")
            c = input("Select [1-4]: ").strip()
            self.write_diagnostic_session("STAGE_5A_SPEED", obs_map.get(c, f"Custom ({c})"))

            if c == "1":
                self.set_param("KV", self.params["KV"] + 0.05)
                self.set_param("KIS", self.params["KIS"] + 0.03)
            elif c == "2":
                self.set_param("KV", max(0.0, self.params["KV"] - 0.03))
                self.set_param("KIS", max(0.0, self.params["KIS"] * 0.5))
            elif c == "3":
                # Firmware ties the lean direction to the Kp sign, so this means the
                # encoders count against their wheels' motion; disable and report
                self.set_param("KV", 0.0)
                self.set_param("KIS", 0.0)
                print("[!] Speed loop disabled. Check PIN_ENCODER_L / PIN_ENCODER_R and motor polarity.")
                break
            elif c == "4":
                break

    def tune_yaw_voltage_trim(self):
        print("\n========================================================")
        print("STAGE 6: GYRO-Z YAW HOLD")
        print("========================================================")
        print("Yaw uses the IMU's Z gyro to hold heading straight.")
        obs_map = {
            "1": "1 - Robot spins or curves in one direction",
            "2": "2 - Yaw axis twitches rapidly left and right",
            "3": "3 - Spins faster in the wrong direction",
            "4": "4 - Tracks straight while balancing (Done)",
        }
        while True:
            state = self.run_active_test_window(
                f"STAGE 6 (Kp_yaw = {self.params['KPY']:.2f} | Ki_yaw = {self.params['KIY']:.3f})"
            )
            if state:
                print(f"[*] Yaw rate at disarm: {state['yaw_rate']:.2f} deg/s")

            print("\nObservation:")
            for k, v in obs_map.items():
                print(f"  {v}")
            c = input("Select [1-4]: ").strip()
            self.write_diagnostic_session("STAGE_6_YAW", obs_map.get(c, f"Custom ({c})"))

            # Gains keep their sign (option 3 flips it), so steps act on magnitude
            sign = -1.0 if (self.params["KPY"] < 0 or self.params["KIY"] < 0) else 1.0
            if c == "1":
                self.set_param("KPY", sign * (abs(self.params["KPY"]) + 0.5))
                self.set_param("KIY", sign * (abs(self.params["KIY"]) + 0.1))
            elif c == "2":
                self.set_param("KPY", sign * max(0.0, abs(self.params["KPY"]) - 0.3))
            elif c == "3":
                self.set_param("KPY", -self.params["KPY"])
                self.set_param("KIY", -self.params["KIY"])
            elif c == "4":
                break

    # ==========================================
    # INTERACTIVE MAIN MENU
    # ==========================================
    def menu(self):
        while True:
            self.print_current_params()
            print("--- SELECT STAGE TO EXECUTE ---")
            print("  [0] Gyro Bias Calibration (still check)")
            print("  [1] Mechanical Balance Point (target_pitch)")
            print("  [2] Motor Deadbands, manual (DBL, DBR)")
            print("  [A] Motor Deadbands, AUTO per wheel (dual encoders)")
            print("  [3] Pitch Proportional Gain (Kp_pitch) [LOGS TO FILE]")
            print("  [4] Pitch Derivative Damping (Kd_pitch) [LOGS TO FILE]")
            print("  [5] Pitch Integral & Trim (Ki_pitch, target_pitch) [LOGS TO FILE]")
            print("  [V] Speed Loop & Auto Balance Point (KV, KIS) [LOGS TO FILE]")
            print("  [6] Gyro-Z Yaw Hold (Kp_yaw, Ki_yaw) [LOGS TO FILE]")
            print("  [L] Record Passive / Free-Fall Log (Gazebo SysID, DISARMED)")
            print("  [R] Record Armed Balancing Log (Gazebo Training CSV)")
            print("  [E] Manually Edit Parameter Values")
            print("  [S] Re-sync All Parameters to ESP32")
            print("  [Q] Disarm & Output Final Code Block")

            choice = input("\nEnter selection: ").strip().upper()

            if choice == "0":
                self.calibrate_gyro()
            elif choice == "1":
                self.tune_target_pitch()
            elif choice == "2":
                self.tune_deadbands()
            elif choice == "A":
                self.tune_deadbands_auto()
            elif choice == "V":
                self.tune_speed_loop()
            elif choice == "3":
                self.tune_kp()
            elif choice == "4":
                self.tune_kd()
            elif choice == "5":
                self.tune_ki_and_trim()
            elif choice == "6":
                self.tune_yaw_voltage_trim()
            elif choice == "L":
                self.record_gazebo_dataset(arm_motors=False)
            elif choice == "R":
                self.record_gazebo_dataset(arm_motors=True)
            elif choice == "E":
                self.edit_params_manually()
            elif choice == "S":
                self.sync_all_params_to_esp32()
            elif choice == "Q":
                self.finish()
                break

    def finish(self):
        try:
            self.send_cmd("DISARM")
        except Exception:
            pass
        print("\n========================================================")
        print("TUNING SESSION ENDED - FINAL PARAMETERS")
        print("========================================================")
        print(f"float target_pitch = {self.params['TP']:.2f}f;")
        print(f"float Kp_pitch     = {self.params['KP']:.2f}f;")
        print(f"float Ki_pitch     = {self.params['KI']:.2f}f;")
        print(f"float Kd_pitch     = {self.params['KD']:.2f}f;\n")
        print(f"float Kp_yaw       = {self.params['KPY']:.2f}f;")
        print(f"float Ki_yaw       = {self.params['KIY']:.3f}f;\n")
        print(f"float Kv_speed     = {self.params['KV']:.3f}f;")
        print(f"float Ki_speed     = {self.params['KIS']:.3f}f;\n")
        print(f"int left_start_db  = {self.params['DBL']};")
        print(f"int left_run_db    = {self.params['DBLR']};")
        print(f"int right_start_db = {self.params['DBR']};")
        print(f"int right_run_db   = {self.params['DBRR']};")
        print(f"int pwm_max = {self.params['PMAX']};")
        print("========================================================\n")
        if self.sock:
            self.sock.close()


if __name__ == "__main__":
    wizard = BalanceTuningWizard(ESP32_MAC, PORT)
    wizard.connect()
    try:
        wizard.menu()
    except KeyboardInterrupt:
        print("\n[!] Interrupted by user.")
        wizard.finish()
