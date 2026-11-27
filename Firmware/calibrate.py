"""
Cuebit calibration tool (photo reflectors + color classifier)

Usage:
    python calibrate.py <serial_port> [--color-time 10] [--pd-samples 100]
                        [--baud 9600] [--csv out.csv] [--no-reset-wait]

    e.g.  python calibrate.py COM5

Flow (everything is driven from this script):
    1. confirm ("Yes") and put the robot into calibration mode ("C")
    2. PD white  : Enter -> robot measures photo reflectors, PC averages
    3. PD black  : Enter -> robot measures photo reflectors, PC averages
    4-8. color white / black / red / green / yellow(=COLOR_BLUE):
         Enter -> robot measures for 10s (20 samples/s). Move the robot slowly
         WITHIN the mark during measurement to get variation.
    9. PC trains the color classifier (multinomial logistic regression,
       same as color_train_eval.py) and shows the accuracy
   10. PD values and coefficients are sent back, verified by echo, and saved to EEPROM

Requires: pip install pyserial numpy scikit-learn
"""
import argparse
import csv
import datetime
import sys
import time

import numpy as np
import serial
from sklearn.linear_model import LogisticRegression
from sklearn.model_selection import train_test_split
from sklearn.preprocessing import StandardScaler

# must match peripheral.h (COLOR_xxx) and class index order of classify() on the robot
CLASS_ORDER = [1, 2, 3, 4, 5]  # class index 0..4 = WHITE, BLACK, RED, GREEN, BLUE(yellow)
LABELS = {1: "WHITE", 2: "BLACK", 3: "RED", 4: "GREEN", 5: "YELLOW"}
PD_NAMES = ["L2", "L1", "R1", "R2"]
PD_MIN_CONTRAST = 20    # same as calibration.cpp
COLOR_RATE = 20         # samples/s (50ms period on the robot)


ACK_TIMEOUT = 1.0      # [s] wait for "#ACK" after sending a command
CMD_RETRIES = 8        # retransmissions of a command (no ACK / NAK)
DATA_TIMEOUT = 3.0     # [s] max gap between data lines during measurement
MIN_VALID_RATIO = 0.95 # measurement is accepted if >= 95% of samples are valid
RESET_NAMES = {0: "power-on", 1: "external(reset pin/DTR)", 2: "brown-out", 3: "watchdog"}


class Abort(Exception):
    pass


class LinkError(RuntimeError):
    """communication with the robot failed (after retries)."""


class MeasureError(RuntimeError):
    """measurement data was incomplete / corrupted."""


def checksum(text):
    c = 0
    for ch in text.encode("ascii", errors="replace"):
        c ^= ch
    return c


def describe_reset(cause):
    try:
        v = int(cause)
    except ValueError:
        return cause
    names = [n for b, n in RESET_NAMES.items() if v & (1 << b)]
    return f"MCUSR=0x{v:02X} ({', '.join(names) if names else 'unknown / cleared by bootloader'})"


class Robot:
    def __init__(self, port, baud, reset_wait, log_path, debug=False, char_delay=0.0):
        self.t0 = time.time()
        self.debug = debug
        self.char_delay = char_delay
        self.log = open(log_path, "w", encoding="utf-8")
        self.seq = 0
        self.rxbuf = b""
        self.boot_count = 0
        self.in_session = False  # True after entering calibration mode (boot = unexpected reset)
        self.stats = {"tx": 0, "rx": 0, "retry": 0, "nak": 0, "garbled": 0, "bad_checksum": 0,
                      "unexpected": 0, "dup_ack": 0, "boot": 0, "i2c_timeout": 0}
        self._log("--", f"open {port} {baud}bps")
        self.ser = serial.Serial(port, baud, timeout=0.1)
        if reset_wait:
            time.sleep(2.5)  # board is reset by DTR when the port is opened
        self.drain()

    # ---- low level ----
    def _log(self, direction, text):
        line = f"{time.time() - self.t0:9.3f} {direction} {text}"
        self.log.write(line + "\n")
        self.log.flush()
        if self.debug:
            print(f"    [{direction}] {text}")

    def send(self, text):
        # "\r\n" before the command terminates any garbage left in the robot's line buffer
        # (e.g. previous command whose '\n' was lost), and both CR and LF are used as
        # terminator so that the line is terminated even if one of them is lost.
        data = ("\r\n" + text + "\r\n").encode("ascii")
        if self.char_delay > 0:
            # gap between characters: robust against baud rate error of the robot's clock
            for b in data:
                self.ser.write(bytes([b]))
                self.ser.flush()
                time.sleep(self.char_delay)
        else:
            self.ser.write(data)
            self.ser.flush()
        self.stats["tx"] += 1
        self._log(">>", text)

    def drain(self, wait=0.0):
        """discard pending input (logged)."""
        end = time.time() + wait
        while True:
            line = self.readline(0.05)
            if line is None and time.time() >= end:
                break

    def readline(self, timeout):
        """read one complete line. returns None on timeout.
        checksum "*HH" is verified and removed; corrupted lines are returned as '!BAD:<line>'."""
        end = time.time() + timeout
        while b"\n" not in self.rxbuf:
            if time.time() >= end:
                return None
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                self.rxbuf += chunk
        raw, self.rxbuf = self.rxbuf.split(b"\n", 1)
        text = raw.decode("ascii", errors="replace").strip("\r\x00 ")
        self.stats["rx"] += 1
        if len(text) >= 3 and text[-3] == "*":
            body, cs = text[:-3], text[-2:]
            try:
                ok = int(cs, 16) == checksum(body)
            except ValueError:
                ok = False
            if not ok:
                self.stats["bad_checksum"] += 1
                self._log("<<", f"{text}   <-- BAD CHECKSUM")
                return "!BAD:" + text
            text = body
        self._log("<<", text)
        if text.startswith("#BOOT"):
            cause = text.split(",")[1] if "," in text else "?"
            if self.in_session:
                self.stats["boot"] += 1
                print(f"\n  !! robot was RESET during calibration ({describe_reset(cause)})")
            else:
                print(f"robot booted ({describe_reset(cause)})")
        return text

    def next_seq(self):
        self.seq = (self.seq + 1) % 256
        return self.seq

    # ---- command with ACK & retransmission ----
    def command(self, cmd, data_prefix=None):
        """send "<seq>:<cmd>" and wait for "#ACK,<seq>,<cmd>".
        - no ACK            : retransmit with the SAME seq (robot does not execute it twice)
        - garbled / ERR     : retransmit with a NEW seq (garbled command was not executed)
        A data line (data_prefix) is also accepted as ACK and returned."""
        seq = self.next_seq()
        for attempt in range(CMD_RETRIES + 1):
            line = f"{seq}:{cmd}"
            self.send(f"{line}*{checksum(line):02X}")  # robot rejects corrupted command (#NAK)
            reason = "no ACK"
            end = time.time() + ACK_TIMEOUT
            while time.time() < end:
                resp = self.readline(max(0.01, end - time.time()))
                if resp is None:
                    break
                if resp.startswith("#NAK,"):
                    # checksum error on the robot: the command was not executed
                    self.stats["nak"] += 1
                    reason = "corrupted on the line (NAK)"
                    break
                if resp.startswith(f"#ACK,{seq},"):
                    echoed = resp.split(",", 2)[2]
                    if echoed == "DUP":
                        self.stats["dup_ack"] += 1
                        return None
                    if echoed == cmd:
                        return None
                    reason = f"garbled (robot received '{echoed}')"
                    self.stats["garbled"] += 1
                    # the robot replies ERR for the garbled line: wait for it briefly
                    self.wait_for(f"ERR,{seq}:", 0.3)
                    break
                if data_prefix and resp.startswith(data_prefix + ","):
                    self._log("--", "data received before ACK (ACK lost), accepted as ACK")
                    return resp
                if resp.startswith("ERR,"):
                    # garbage line (e.g. lost terminator): not our command -> keep waiting
                    self.stats["garbled"] += 1
                    self._log("--", f"robot reported garbage line: {resp}")
                    continue
                self._unexpected(resp)
            if attempt == CMD_RETRIES:
                break
            self.stats["retry"] += 1
            if reason.startswith("garbled"):
                seq = self.next_seq()  # garbled command was not executed -> new seq
            self._log("--", f"{reason} for '{line}', retransmit ({attempt + 1}/{CMD_RETRIES})")
            print(f"\n  ({reason}, retransmit {attempt + 1}/{CMD_RETRIES})")
        raise LinkError(f"no valid ACK for '{cmd}' after {CMD_RETRIES} retransmissions\n" + self.diagnose())

    def _unexpected(self, resp):
        if resp.startswith("#ACK,"):
            return  # late ACK of a retransmitted command
        self.stats["unexpected"] += 1
        # leftover data lines / boot message are only logged
        if not resp.startswith(("#BOOT", "D,", "P,", "!BAD:", "#END", "#WARN")):
            print(f"\n  [robot] {resp}")

    def wait_for(self, prefix, timeout=3.0):
        end = time.time() + timeout
        while time.time() < end:
            resp = self.readline(max(0.01, end - time.time()))
            if resp is None:
                break
            if resp.startswith(prefix):
                return resp
            if resp.startswith("ERR,"):
                self.stats["garbled"] += 1
                self._log("--", f"robot reported garbage line: {resp}")
                continue
            self._unexpected(resp)
        return None

    # ---- diagnosis / recovery ----
    def ping(self):
        try:
            self.command("PING")
        except LinkError:
            return None
        resp = self.wait_for("#PONG", 1.5)
        if resp is None:
            return None
        p = [int(v) for v in resp.split(",")[1:]] + [-1, -1, -1]  # older firmware: fewer fields
        return {"uptime": p[0] / 1000.0, "free_ram": p[1], "i2c_timeout": p[2],
                "rx_bad": p[3], "rx_over": p[4], "rx_nak": p[5]}

    @staticmethod
    def ping_text(st):
        return (f"uptime {st['uptime']:.1f}s, free RAM {st['free_ram']} bytes, "
                f"I2C timeouts {st['i2c_timeout']}, corrupted RX bytes {st['rx_bad']}, "
                f"RX overflow {st['rx_over']}, rejected commands {st['rx_nak']}")

    def diagnose(self):
        """find out the state of the robot and bring it back to calibration mode if possible."""
        msgs = ["--- diagnosis ---"]
        self.drain(0.3)
        st = self.ping()
        if st:
            msgs.append("robot is alive in calibration mode: " + self.ping_text(st))
            msgs.append("-> the command or its response was probably lost on the serial line.")
            if st["rx_bad"] > 0 or st["rx_nak"] > 0:
                msgs.append("-> robot received corrupted bytes: baud rate error (robot clock) or "
                            "noisy line. try '--char-delay 0.005'.")
        else:
            self.send("C")
            if self.wait_for("#CAL", 2.0):
                msgs.append("robot was in NORMAL mode (not in calibration mode) -> re-entered calibration mode.")
                if self.stats["boot"] > self.boot_count:
                    msgs.append("-> robot had been RESET (see '#BOOT' message / reset cause above).")
                else:
                    msgs.append("-> probably reset (power dip?) without boot message being received.")
            else:
                msgs.append("robot does NOT respond at all (hung-up, disconnected or power off).")
                msgs.append("-> check cable/battery, reset the robot and retry.")
        self.boot_count = self.stats["boot"]
        msgs.append(f"link stats: {self.stats}")
        text = "\n".join("  " + m for m in msgs)
        self._log("--", text)
        return text

    def enter_calibration(self):
        self.send("X")  # in case the robot remained in calibration mode (ignored in normal mode)
        self.drain(0.5)
        self.boot_count = self.stats["boot"]
        n_try = 6  # the first commands may be lost while a wireless link is being established
        for attempt in range(n_try):
            self.send("C")
            if self.wait_for("#CAL", 2.0):
                st = self.ping()
                if st:
                    self.in_session = True
                    print("robot is in calibration mode (LED blue). " + self.ping_text(st))
                    return
                # PING failed: the robot may already be in calibration mode. exit and retry
                self.send("X")
                self.drain(0.3)
            self.stats["retry"] += 1
            print(f"  (no response to 'C', retry {attempt + 1}/{n_try - 1})")
        raise LinkError("cannot enter calibration mode\n" + self.diagnose())

    # ---- measurement ----
    def measure(self, cmd, prefix, n, label, n_fields=4):
        """send MP<n>/MC<n> and collect data lines."""
        rows, bad = [], 0
        t0 = time.time()
        line = self.command(f"{cmd}{n}", data_prefix=prefix)
        end_info = None
        while True:
            if line is None:
                line = self.readline(DATA_TIMEOUT)
            if line is None:
                print()
                raise MeasureError(f"data stream stopped after {len(rows)}/{n} samples "
                                   f"({time.time() - t0:.1f}s)\n" + self.diagnose())
            if line.startswith("#END"):
                end_info = line.split(",")
                break
            if line.startswith(prefix + ","):
                try:
                    vals = [float(v) for v in line.split(",")[1:]]
                    if len(vals) != n_fields:
                        raise ValueError
                    rows.append(vals)
                except ValueError:
                    bad += 1
                    self._log("--", f"malformed data line: {line}")
                k = len(rows)
                if k % 5 == 0 or k == n:
                    print(f"\r  {label}: {k}/{n}  ({time.time() - t0:4.1f}s)", end="", flush=True)
            elif line.startswith("!BAD:"):
                bad += 1
            elif line.startswith("#WARN,I2C_TIMEOUT"):
                self.stats["i2c_timeout"] += 1
            elif line.startswith("ERR,"):
                print()
                raise MeasureError(f"robot error: {line}")
            else:
                self._unexpected(line)
            line = None
        print()
        info = ""
        if end_info and len(end_info) >= 4:
            info = f", robot free RAM {end_info[2]} bytes, I2C timeouts {end_info[3]}"
        missing = max(0, n - len(rows) - bad)
        if bad or missing:
            print(f"  warning: {len(rows)}/{n} valid samples ({bad} corrupted, {missing} missing{info})")
        if len(rows) < n * MIN_VALID_RATIO:
            raise MeasureError(f"too few valid samples: {len(rows)}/{n}\n" + self.diagnose())
        return np.array(rows)

    def set_and_verify(self, cmd, values, rtol=1e-3, atol=2e-6):
        line = cmd + "," + ",".join(values)
        sent = [float(v) for v in line.split(",")[1:]]
        for attempt in range(CMD_RETRIES + 1):
            self.command(line)
            resp = self.wait_for("OK," + cmd.split(",")[0], 2.0)
            if resp is None:
                self.stats["retry"] += 1
                print(f"  (no echo for '{cmd}', retry {attempt + 1}/{CMD_RETRIES})")
                continue
            echo = [float(v) for v in resp.split(",")[2:]]
            # coefficients are echoed with 6 decimals
            if len(sent) == len(echo) and np.allclose(sent, echo, rtol=rtol, atol=atol):
                return
            self.stats["retry"] += 1
            print(f"  (echo mismatch: sent '{line}', got '{resp}', retry {attempt + 1}/{CMD_RETRIES})")
        raise LinkError(f"cannot set '{cmd}'\n" + self.diagnose())

    def save(self):
        for attempt in range(CMD_RETRIES + 1):
            self.command("SAVE")
            resp = self.wait_for("#SAVED", 3.0)
            if resp:
                return resp
            self.stats["retry"] += 1
            print(f"  (no response to SAVE, retry {attempt + 1}/{CMD_RETRIES})")
        raise LinkError("SAVE failed\n" + self.diagnose())

    def close(self):
        self._log("--", f"close. stats: {self.stats}")
        self.ser.close()
        self.log.close()


def prompt_enter(msg):
    ans = input(f"\n{msg}\n  -> press Enter to measure ('q' to quit): ").strip().lower()
    if ans == "q":
        raise Abort()


def measure_step(robot, msg, func):
    """prompt -> measure. on failure, show the reason and let the user retry the step."""
    prompt_enter(msg)
    while True:
        try:
            return func()
        except (MeasureError, LinkError) as e:
            print(f"\n  ERROR: {e}")
            ans = input("  -> press Enter to RETRY this step ('q' to quit): ").strip().lower()
            if ans == "q":
                raise Abort()


def train(X, y):
    """returns (coef[5][5] in robot class order, accuracy)."""
    def fit(Xf, yf):
        sc = StandardScaler()
        m = LogisticRegression(solver="lbfgs", max_iter=2000)  # multinomial for >2 classes
        m.fit(sc.fit_transform(Xf), yf)
        return sc, m

    # holdout check (train 70% / test 30%, stratified) to see generalization
    Xtr, Xte, ytr, yte = train_test_split(X, y, test_size=0.3, stratify=y, random_state=0)
    sc_h, m_h = fit(Xtr, ytr)
    print(f"\nholdout accuracy (train 70% / test 30%): {m_h.score(sc_h.transform(Xte), yte):.4f}")

    # final model uses all samples
    scaler, model = fit(X, y)
    raw_w = model.coef_ / scaler.scale_
    raw_b = model.intercept_ - np.dot(model.coef_, scaler.mean_ / scaler.scale_)
    coef = np.hstack([raw_w, raw_b.reshape(-1, 1)])
    coef = coef[[list(model.classes_).index(c) for c in CLASS_ORDER]]

    # verify with the same logic as classify() on the robot (float32)
    c32 = coef.astype(np.float32)
    scores = X.astype(np.float32) @ c32[:, :4].T + c32[:, 4]
    pred = np.array(CLASS_ORDER)[np.argmax(scores, axis=1)]
    acc = float(np.mean(pred == y))
    print("--- per-class accuracy (all samples, robot float32 logic) ---")
    for c in CLASS_ORDER:
        m = y == c
        print(f"  {LABELS[c]:7s}: {np.mean(pred[m] == c):.3f} ({np.sum(pred[m] == c)}/{np.sum(m)})")
        wrong = pred[m][pred[m] != c]
        if len(wrong):
            u, n = np.unique(wrong, return_counts=True)
            print("      misclassified as: " + ", ".join(f"{LABELS[a]}x{b}" for a, b in zip(u, n)))
    print(f"total accuracy: {acc:.4f}")
    return coef, acc


def print_c_array(coef):
    print("\n/* C array (for default values in peripheral.cpp) */")
    print("float colorWeights[N_COLOR_CLASS][N_COLOR_COEF] = {")
    for i, row in enumerate(coef):
        comma = "," if i < len(coef) - 1 else ""
        print("\t{" + ", ".join(f"{v:.6f}" for v in row) + "}" + comma)
    print("};")


def save_csv(path, X, y):
    with open(path, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["r", "g", "b", "w", "label"])  # compatible with color_train_eval.py
        for row, lab in zip(X, y):
            wr.writerow([*row, int(lab)])
    print(f"color samples saved to {path}")


def pd_summary(name, data):
    avg = np.rint(data.mean(axis=0)).astype(int)
    print(f"  PD {name}: " + "  ".join(
        f"{n}={a} (sd {s:.1f})" for n, a, s in zip(PD_NAMES, avg, data.std(axis=0))))
    return avg


def run(robot, args):
    n_color = int(round(args.color_time * COLOR_RATE))

    # 1. confirm & enter calibration mode
#    ans = input("Enter calibration mode (PD white/black + color classifier)? Type 'Yes': ").strip()
#    if ans.lower() != "yes":
#        raise Abort()
    robot.enter_calibration()

    # 2-3. photo reflectors
    pd_white = pd_summary("white", measure_step(
        robot, "[1/7] Put ALL photo reflectors on WHITE.",
        lambda: robot.measure("MP", "P", args.pd_samples, "PD white")))
    pd_black = pd_summary("black", measure_step(
        robot, "[2/7] Put ALL photo reflectors on BLACK.",
        lambda: robot.measure("MP", "P", args.pd_samples, "PD black")))
    pd_ok = all(w > 0 and w <= 1023 and w >= b + PD_MIN_CONTRAST for b, w in zip(pd_black, pd_white))
    if not pd_ok:
        print("WARNING: white/black contrast too small. PD values will NOT be saved.")

    # 4-8. color sensor
    print(f"\nColor: {args.color_time:g}s per color ({n_color} samples). "
          "Move the robot slowly WITHIN the mark (do not leave it) while measuring.")
    Xs, ys = [], []
    for step, label in enumerate(CLASS_ORDER, start=3):
        data = measure_step(
            robot, f"[{step}/7] Put color sensor on {LABELS[label]}.",
            lambda: robot.measure("MC", "D", n_color, LABELS[label]))
        Xs.append(data)
        ys.append(np.full(len(data), label))
    X = np.vstack(Xs)
    y = np.concatenate(ys)
    save_csv(args.csv, X, y)

    # 9. train
    coef = None
    try:
        coef, acc = train(X, y)
        print_c_array(coef)
    except Exception as e:
        print(f"training failed: {e} (color coefficients will NOT be saved)")

    # 10. send & save
    print("\n--- values to be saved ---")
    if pd_ok:
        print("  PD black: " + ", ".join(f"{n}={v}" for n, v in zip(PD_NAMES, pd_black)))
        print("  PD white: " + ", ".join(f"{n}={v}" for n, v in zip(PD_NAMES, pd_white)))
    if coef is not None:
        print("  color coefficients (above)")
    if not pd_ok and coef is None:
        print("  nothing to save.")
        return
    ans = input("Save to robot EEPROM? [Y/n] ").strip().lower()
    if ans not in ("", "y", "yes"):
        print("not saved.")
        return
    while True:
        try:
            if pd_ok:
                robot.set_and_verify("SB", [str(v) for v in pd_black])
                robot.set_and_verify("SW", [str(v) for v in pd_white])
            if coef is not None:
                for c, row in enumerate(coef):
                    robot.set_and_verify(f"SC,{c}", [f"{v:.7g}" for v in row])
            resp = robot.save()
            break
        except LinkError as e:
            # measured data is kept: sending can be retried without measuring again
            print(f"\n  ERROR: {e}")
            ans = input("  -> press Enter to RETRY sending ('q' to quit): ").strip().lower()
            if ans == "q":
                raise Abort()
    print(f"robot: {resp}")
    exp_pd, exp_color = int(pd_ok), int(coef is not None)
    if resp != f"#SAVED,PD={exp_pd},COLOR={exp_color}":
        print("WARNING: saved state differs from expected!")
    else:
        print("calibration saved to EEPROM.")


def main():
    ap = argparse.ArgumentParser(description="Cuebit PD / color calibration")
    ap.add_argument("port", help="serial port (e.g. COM5, /dev/ttyUSB0)")
    ap.add_argument("--color-time", type=float, default=10.0,
                    help="measurement time per color [s] (default 10, 20 samples/s)")
    ap.add_argument("--pd-samples", type=int, default=100,
                    help="photo reflector samples for white/black (default 100)")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--csv", help="file to save color samples (default: color_cal_YYYYmmdd_HHMMSS.csv)")
    ap.add_argument("--no-reset-wait", action="store_true",
                    help="do not wait for reboot after opening the port")
    ap.add_argument("--log", help="communication log file (default: calib_log_YYYYmmdd_HHMMSS.txt)")
    ap.add_argument("--debug", action="store_true", help="print all serial communication")
    ap.add_argument("--char-delay", type=float, default=0.002,
                    help="delay between transmitted characters [s] (default 0.002, 0 = no delay)")
    args = ap.parse_args()
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    args.csv = args.csv or f"color_cal_{stamp}.csv"
    args.log = args.log or f"calib_log_{stamp}.txt"

    robot = Robot(args.port, args.baud, not args.no_reset_wait, args.log, args.debug,
                  args.char_delay)
    status = 0
    try:
        run(robot, args)
    except (Abort, KeyboardInterrupt):
        print("\naborted. nothing saved.")
    except Exception as e:
        print(f"\nERROR: {e}")
        status = 1
    finally:
        try:
            robot.send("X")  # exit calibration mode (ignored in normal mode)
            robot.drain(0.3)
        finally:
            s = robot.stats
            print(f"\nlink stats: retries={s['retry']}, NAK(PC->robot corrupted)={s['nak']}, "
                  f"bad checksum(robot->PC)={s['bad_checksum']}, "
                  f"robot resets={s['boot']}, I2C timeouts={s['i2c_timeout']}, "
                  f"unexpected lines={s['unexpected']}")
            print(f"communication log: {args.log}")
            robot.close()
    sys.exit(status)


if __name__ == "__main__":
    main()
