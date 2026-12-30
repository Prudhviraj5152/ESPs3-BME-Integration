# ESPs3_BME866 — ESP32-S3 + BME688 (BSEC 2.6.1.0) ESP-IDF Project

## Hardware Wiring
| BME688 Pin | ESP32-S3 Pin | Notes |
| :--- | :--- | :--- |
| **SDA** | `GPIO 8` | 100 kHz I2C |
| **SCL** | `GPIO 9` | 100 kHz I2C |
| **VCC** | `3.3V` | Never connect 5V directly to BME688 |
| **GND** | `GND` | Common ground |
| **SDO** | `GND` | Sets I2C address `0x76` (`0x77` if tied to 3.3V) |

## Build & Flash (ESP-IDF)
```powershell
cd D:\Projects\Develop_code\BME_ESPS3\ESPs3_BME866
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash
```

## PC Data Collector (Generates `.csv`, `.bmerawdata`, `.bmelabelinfo`)
```powershell
cd tools
pip install -r requirements.txt
python bme688_pc_collector.py --port COMx
```

### Commands
- `START NORMAL_AIR` — Streams 10-step HP-354 scans every 12 s; Python writes `.csv`, `.bmerawdata`, and `.bmelabelinfo` into `tools/recordings/`.
- `STOP` — Stops recording (or `LIVE`) and finalizes the 3 files.
- `LIVE` — Runs BSEC 2.6.1.0 `BME68X_PARALLEL_MODE` and streams `MATCH=<CLASS> (%)` every ~10.8 s.
- `LIVE OFF` / `STATUS` / `BSEC` / `HELP`
