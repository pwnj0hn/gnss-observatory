# GNSS Observatory

Live-only terminal application for a serial NMEA GNSS receiver. Python 3.10+.

## Linux Mint / Ubuntu

```bash
sudo apt install python3-venv
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python gnss_observatory.py
```

Default `/dev/ttyUSB0`, 115200 baud. Override with `-p /dev/ttyACM0 -b 9600`. Use `--fps 12` for faster rendering. Close other programs using the serial port. If permission is denied, check `ls -l /dev/ttyUSB0` and membership of the `dialout` group; `sudo usermod -aG dialout "$USER"` followed by a fresh login usually resolves that on Mint. A stable `/dev/serial/by-id/...` path is recommended.

## Views

- 1 Radar: animated sky view, recent trails, colored C/N0 bars and navigation status.
- 2 Signals: rolling constellation history, per-satellite waterfall, approximate sector summary, signal IDs and angles.
- 3 Position: scatter relative to the oldest retained sample, radial percentiles around the mean and drift. For a stationary receiver only; not absolute accuracy.
- 4 Integrity: heuristic signal drops, position/clock discontinuities, fix/link status and HDOP; not definitive attack detection.
- 5 Timing: UTC and host-minus-GNSS offset at receipt, not PPS-grade time.
- 6 NMEA: recent validated raw sentences and counts (RAM only).
- 7 Statistics: peak visibility, fix duration, counts and rolling signal statistics.
- 8 Settings: serial settings and adjustable anomaly thresholds.

Number keys 1–8 switch views when not editing an input. F freezes the display while ingestion continues, R resets analysis history, Q exits. Tabs can also be selected with the mouse. No recording, replay, simulated receiver, network server or persistent data storage. Histories are bounded in memory (about 5 minutes for signals, up to 3600 position samples). Waterfall displays the most recent samples fitting the terminal width. NMEA IDs and signal IDs depend on receiver firmware; missing C/N0 is shown as unknown. Mixed GN talker PRNs may be ambiguous. GSA associations expire after 10 seconds and satellite signal measurements after 15 seconds.

## Testing status

Python compilation and isolated datamotor smoke tests were run. Textual, pyserial and pynmea2 were unavailable in the build environment, so real serial communication and interactive UI have not been verified there.
