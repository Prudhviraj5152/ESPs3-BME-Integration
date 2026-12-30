#!/usr/bin/env python3
"""
ESP32-S3 BME688 PC Collector & Command Console
----------------------------------------------
1. Connects to ESP32-S3 over USB/UART (default 115200 baud).
2. Sends interactive commands (START <LABEL>, STOP, LIVE, LIVE OFF, BSEC, STATUS, HELP).
3. When START <LABEL> is active, collects [DATA_RAW] lines from ESP32-S3 and
   generates all 3 files in ./recordings/:
     - <session>.csv          (16-column spreadsheet)
     - <session>.bmerawdata   (Bosch BME AI-Studio v3.2.1 raw JSON)
     - <session>.bmelabelinfo (Bosch BME AI-Studio label metadata)

Usage:
    python bme688_pc_collector.py --port COM8
"""

import argparse
import json
import os
import sys
import threading
import time
from datetime import datetime, timezone

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("ERROR: pyserial not installed. Run: pip install -r requirements.txt")
    sys.exit(1)

HP354_OFFSETS_MS = [0, 700, 980, 2380, 6412, 7112, 7812, 8512, 9212, 9912]

BME_CONFIG_HEADER_BODY = (
    '{"configHeader":{"dateCreated_ISO":"2026-11-17T09:00:00Z","appVersion":"3.2.1",'
    '"boardType":"board_8","boardMode":"burn_in","boardLayout":"grouped"},'
    '"configBody":{"heaterProfiles":[{"id":"heater_354","timeBase":140,'
    '"temperatureTimeVectors":[[320,5],[100,2],[100,10],[100,30],[200,5],[200,5],[200,5],[320,5],[320,5],[320,5]]}],'
    '"dutyCycleProfiles":[{"id":"duty_1","numberScanningCycles":1,"numberSleepingCycles":0}],'
    '"sensorConfigurations":['
    '{"sensorIndex":0,"heaterProfile":"heater_354","dutyCycleProfile":"duty_1"},'
    '{"sensorIndex":1,"heaterProfile":"heater_354","dutyCycleProfile":"duty_1"},'
    '{"sensorIndex":2,"heaterProfile":"heater_354","dutyCycleProfile":"duty_1"},'
    '{"sensorIndex":3,"heaterProfile":"heater_354","dutyCycleProfile":"duty_1"},'
    '{"sensorIndex":4,"heaterProfile":"heater_354","dutyCycleProfile":"duty_1"},'
    '{"sensorIndex":5,"heaterProfile":"heater_354","dutyCycleProfile":"duty_1"},'
    '{"sensorIndex":6,"heaterProfile":"heater_354","dutyCycleProfile":"duty_1"},'
    '{"sensorIndex":7,"heaterProfile":"heater_354","dutyCycleProfile":"duty_1"}]},\n'
)

BME_DATACOLUMNS = (
    '"rawDataBody":{"dataColumns":['
    '{"name":"Sensor Index","unit":"","format":"integer","key":"sensor_index","colId":1},'
    '{"name":"Sensor ID","unit":"","format":"integer","key":"sensor_id","colId":2},'
    '{"name":"Time Since PowerOn","unit":"Milliseconds","format":"integer","key":"timestamp_since_poweron","colId":3},'
    '{"name":"Real time clock","unit":"Unix Timestamp: seconds since Jan 01 1970. (UTC); 0 = missing","format":"integer","key":"real_time_clock","colId":4},'
    '{"name":"Temperature","unit":"DegreesCelcius","format":"float","key":"temperature","colId":5},'
    '{"name":"Pressure","unit":"Hectopascals","format":"float","key":"pressure","colId":6},'
    '{"name":"Relative Humidity","unit":"Percent","format":"float","key":"relative_humidity","colId":7},'
    '{"name":"Resistance Gassensor","unit":"Ohms","format":"float","key":"resistance_gassensor","colId":8},'
    '{"name":"Heater Profile Step Index","unit":"","format":"integer","key":"heater_profile_step_index","colId":9},'
    '{"name":"Scanning Mode Enabled","unit":"","format":"boolean","key":"scanning_enabled","colId":10},'
    '{"name":"Scanning Cycle Index","unit":"","format":"integer","key":"scanning_cycle_index","colId":11},'
    '{"name":"Label Tag","unit":"","format":"integer","key":"label_tag","colId":12},'
    '{"name":"Error Code","unit":"","format":"integer","key":"error_code","colId":13}'
    '],"dataBlock":['
)


class SessionRecorder:
    def __init__(self, out_dir: str):
        self.out_dir = out_dir
        os.makedirs(self.out_dir, exist_ok=True)
        self.active = False
        self.label = ""
        self.csv_fp = None
        self.bme_fp = None
        self.bme_path = ""
        self.csv_path = ""
        self.label_path = ""
        self.first_entry = True
        self.start_uptime_ms = None

    def start(self, label: str):
        if self.active:
            self.stop()
        self.label = label.strip().upper() or "NORMAL_AIR"
        now = datetime.now()
        utc_now = datetime.now(timezone.utc)
        base = f"{now.strftime('%Y%m%d_%H%M%S')}_{self.label}_0"
        self.csv_path = os.path.join(self.out_dir, f"{base}.csv")
        self.bme_path = os.path.join(self.out_dir, f"{base}.bmerawdata")
        self.label_path = os.path.join(self.out_dir, f"{base}.bmelabelinfo")

        self.csv_fp = open(self.csv_path, "w", encoding="utf-8", newline="")
        self.csv_fp.write(
            "timestamp_ms,sample_idx,label,temp_c,humidity_rh,pressure_hpa,"
            "r_gas_0,r_gas_1,r_gas_2,r_gas_3,r_gas_4,r_gas_5,r_gas_6,r_gas_7,r_gas_8,r_gas_9\n"
        )
        self.csv_fp.flush()

        self.bme_fp = open(self.bme_path, "w", encoding="utf-8", newline="")
        self.bme_fp.write(BME_CONFIG_HEADER_BODY)
        raw_hdr_obj = {
            "counterPowerOnOff": 1,
            "seedPowerOnOff": f"{int(time.time()) & 0xFFFF:04X}",
            "counterFileLimit": 0,
            "dateCreated": str(int(utc_now.timestamp())),
            "dateCreated_ISO": utc_now.strftime("%Y-%m-%dT%H:%M:%SZ"),
            "firmwareVersion": "2.1.0",
            "boardId": "Board_ESP32S3",
        }
        raw_hdr = '  "rawDataHeader": ' + json.dumps(raw_hdr_obj, indent=2) + ",\n"
        self.bme_fp.write(raw_hdr)
        self.bme_fp.write(BME_DATACOLUMNS)
        self.bme_fp.flush()

        self.first_entry = True
        self.start_uptime_ms = None
        self.active = True
        print(f"\n[PC RECORDER] Opened session files for '{self.label}':\n  {self.csv_path}\n  {self.bme_path}")

    def add_row(self, payload: str):
        parts = [p.strip() for p in payload.split(",")]
        if len(parts) != 16:
            return
        ts_ms = int(parts[0])
        sample_idx = int(parts[1])
        lbl = parts[2]
        temp_c, hum_rh, pres_hpa = parts[3], parts[4], parts[5]
        r_vals = parts[6:16]

        if not self.active:
            self.start(lbl)

        if self.start_uptime_ms is None:
            self.start_uptime_ms = ts_ms

        self.csv_fp.write(",".join(parts) + "\n")
        self.csv_fp.flush()

        now_epoch = int(time.time())
        for step in range(10):
            step_ms = ts_ms + HP354_OFFSETS_MS[step]
            prefix = "" if self.first_entry else ","
            self.first_entry = False
            entry = f"{prefix}\n      [0, 1, {step_ms}, {now_epoch}, {temp_c}, {pres_hpa}, {hum_rh}, {r_vals[step]}, {step}, 1, {sample_idx}, 1, 0]"
            self.bme_fp.write(entry)
        self.bme_fp.flush()

    def stop(self):
        if not self.active:
            return
        if self.csv_fp:
            self.csv_fp.flush()
            self.csv_fp.close()
            self.csv_fp = None
        if self.bme_fp:
            self.bme_fp.write("\n    ]\n  }\n}\n")
            self.bme_fp.flush()
            self.bme_fp.close()
            self.bme_fp = None

        label_info = {
            "labelInformation": [
                {
                    "labelTag": 1,
                    "labelName": self.label,
                    "labelDescription": "ESP32S3_BME688",
                }
            ]
        }
        with open(self.label_path, "w", encoding="utf-8") as lf:
            json.dump(label_info, lf)
            lf.write("\n")

        self.active = False
        print(f"\n[PC RECORDER] Saved 3 files for '{self.label}':\n  - {self.csv_path}\n  - {self.bme_path}\n  - {self.label_path}")


def main():
    parser = argparse.ArgumentParser(description="ESP32-S3 BME688 Serial Command & Dataset Collector")
    parser.add_argument("--port", help="COM port (e.g. COM22 or /dev/ttyACM0); auto-detect if omitted")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--out", default="recordings", help="Output folder for .csv/.bmerawdata/.bmelabelinfo")
    args = parser.parse_args()

    port = args.port
    if not port:
        candidates = list(serial.tools.list_ports.comports())
        usb_uart_ports = [
            item for item in candidates
            if any(name in (item.description or "").upper() for name in ("CP210", "CH340", "USB SERIAL"))
        ]
        if len(usb_uart_ports) == 1:
            port = usb_uart_ports[0].device
        elif len(candidates) == 1:
            port = candidates[0].device
        else:
            print("ERROR: Could not identify a unique ESP32 USB/UART port. Specify one with --port.")
            print("Available ports:")
            for item in candidates:
                print(f"  {item.device}: {item.description}")
            sys.exit(2)

    try:
        ser = serial.Serial(port, args.baud, timeout=0.2)
        ser.dtr = False
        ser.rts = False
    except serial.SerialException as exc:
        print(f"ERROR: Could not open serial port '{port}': {exc}")
        print("Close the ESP-IDF monitor or another application using this port, then retry.")
        sys.exit(1)

    if not args.port:
        print(f"Auto-selected serial port {port}")

    recorder = SessionRecorder(args.out)
    stop_event = threading.Event()

    def reader():
        while not stop_event.is_set():
            try:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                print(f"ESP32> {line}")
                if line.startswith("[REC_START]"):
                    lbl = line.split("]", 1)[1].strip().split(",")[0]
                    recorder.start(lbl)
                elif line.startswith("[DATA_RAW]"):
                    payload = line.split("]", 1)[1].strip()
                    recorder.add_row(payload)
                elif line.startswith("[REC_STOP]"):
                    recorder.stop()
            except Exception as exc:
                if not stop_event.is_set():
                    print(f"[SERIAL ERR] {exc}")
                break

    t = threading.Thread(target=reader, daemon=True)
    t.start()

    print(f"Connected to {port} @ {args.baud}. Type commands (START <LABEL>, STOP, LIVE, LIVE OFF, STATUS, HELP) or 'quit':")
    try:
        while True:
            cmd = input("cmd > ").strip()
            if cmd.lower() in ("quit", "exit"):
                break
            if cmd:
                ser.write((cmd + "\n").encode("utf-8"))
                ser.flush()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop_event.set()
        recorder.stop()
        ser.close()


if __name__ == "__main__":
    main()