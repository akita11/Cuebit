"""
Cuebit run log viewer (for line trace Kp/Kd tuning)

Usage:
    python runlog.py <serial_port> [--baud 9600] [--no-reset-wait] [--no-plot]
    python runlog.py --file runlog_xxx.csv        # plot a saved CSV again

    e.g.  python runlog.py COM5

The robot saves the last samples (line, vL, vR) to EEPROM when it stops by line lost
(or by 'Ls'). Opening the serial port resets the robot, but the log in EEPROM survives.
This script stops line trace ('t'), requests the log ('L'), saves it as
runlog_YYYYMMDD_HHMMSS.csv and plots it (matplotlib, optional).

Requires: pip install pyserial [matplotlib]
"""
import argparse
import csv
import datetime
import sys
import time

REASONS = {1: "line lost", 2: "manual (Ls)"}


def fetch(port, baud, reset_wait):
    import serial
    with serial.Serial(port, baud, timeout=0.5) as ser:
        if reset_wait:
            # opening the port resets the robot; wait for "#BOOT"
            t0 = time.time()
            while time.time() - t0 < 5.0:
                line = ser.readline().decode(errors="replace").strip()
                if line.startswith("#BOOT"):
                    break
        ser.write(b"\r\nt\r\n")  # stop line trace (robot must not run / overwrite the log)
        time.sleep(0.3)
        ser.reset_input_buffer()
        ser.write(b"\r\nL\r\n")
        header, rows = None, []
        t0 = time.time()
        while time.time() - t0 < 10.0:
            line = ser.readline().decode(errors="replace").strip()
            if not line:
                continue
            if line.startswith("#RUNLOG"):
                if line == "#RUNLOG,none":
                    raise RuntimeError("no run log saved in the robot")
                header = line
            elif line == "#END":
                break
            elif header and line[0].isdigit():
                rows.append(line.split(","))
        if header is None:
            raise RuntimeError("no response from the robot")
    return header, rows


def save(header, rows):
    name = datetime.datetime.now().strftime("runlog_%Y%m%d_%H%M%S.csv")
    with open(name, "w", newline="") as f:
        f.write(header + "\n")
        w = csv.writer(f)
        w.writerow(["t_ms", "line", "vL", "vR", "lost"])
        w.writerows(rows)
    return name


def load(name):
    with open(name) as f:
        header = f.readline().strip()
        rows = [r for r in csv.reader(f)][1:]
    return header, rows


def describe(header):
    h = header.split(",")
    reason, n, decim, kp, kd, vn, vmin = int(h[1]), h[2], h[3], h[4], h[5], h[6], h[7]
    return (f"stop={REASONS.get(reason, reason)}  n={n}  decim={decim}  "
            f"Kp={kp}  Kd={kd}  Vn={vn}  Vmin={vmin}")


def summary(rows):
    t = [int(r[0]) for r in rows]
    dts = [b - a for a, b in zip(t, t[1:])]
    lost = [r for r in rows if r[4] == "1"]
    if dts:
        dts_s = sorted(dts)
        print(f"sample period: median {dts_s[len(dts_s)//2]} ms, max {max(dts)} ms "
              f"(255 = saturated / line lost gap)")
    print(f"span: {t[-1] - t[0]} ms, lost markers: {len(lost)}")


def plot(title, rows, png):
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed: plot skipped")
        return
    t = [int(r[0]) for r in rows]
    line = [float(r[1]) for r in rows]
    vl = [float(r[2]) for r in rows]
    vr = [float(r[3]) for r in rows]
    lost_t = [int(r[0]) for r in rows if r[4] == "1"]
    fig, (a1, a2) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
    a1.plot(t, line, ".-", label="line (+: right)")
    a1.axhline(0, color="gray", lw=0.5)
    a1.set_ylim(-2.2, 2.2)
    a1.set_ylabel("line")
    a2.plot(t, vl, ".-", label="vL")
    a2.plot(t, vr, ".-", label="vR")
    a2.set_ylabel("speed")
    a2.set_xlabel("t [ms]")
    for a in (a1, a2):
        for x in lost_t:
            a.axvline(x, color="red", ls="--", lw=1)
        a.legend(loc="upper left")
        a.grid(alpha=0.3)
    a1.set_title(title + "   (red dashed: line lost)", fontsize=9)
    fig.tight_layout()
    fig.savefig(png)
    print(f"plot saved: {png}")
    plt.show()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--no-reset-wait", action="store_true")
    ap.add_argument("--no-plot", action="store_true")
    ap.add_argument("--file", help="plot a saved CSV instead of reading the robot")
    args = ap.parse_args()

    if args.file:
        header, rows = load(args.file)
        name = args.file
    elif args.port:
        header, rows = fetch(args.port, args.baud, not args.no_reset_wait)
        name = save(header, rows)
        print(f"saved: {name}")
    else:
        ap.print_help()
        sys.exit(1)
    if not rows:
        print("log is empty")
        sys.exit(1)
    title = describe(header)
    print(title)
    summary(rows)
    if not args.no_plot:
        plot(title, rows, name.rsplit(".", 1)[0] + ".png")


if __name__ == "__main__":
    main()
