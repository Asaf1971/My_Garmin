# ESP32-S3 AMOLED V2 bring-up

This PlatformIO project is independent of the Python simulator. It is a
**build-only starting point**. The default firmware is a simple USB serial
test; the display and I2C test programs are separate and have not been
validated on hardware.

The generic ESP32-S3 board configuration assumes 16 MB QIO flash and 8 MB
octal PSRAM. Waveshare documents 16 MB flash and 8 MB PSRAM, but verify the
actual board revision, flash, memory mode, power management, and pin mapping
before any upload. The configured partition table is not claimed to match the
factory table; uploading it could overwrite existing data. The current
PlatformIO platform uses Arduino-ESP32 2.0.17;
Waveshare's Arduino examples specify at least 3.0.6. This skeleton does not
include those examples or their V2 drivers. Choose and validate a compatible
toolchain and V2-specific drivers before implementing peripherals.

## Build only

From the repository root, using the existing PlatformIO Core installation:

```powershell
$Pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
& $Pio run -d hw\esp32_amoled_v2 -j 1
```

`pio run` builds `src/simple_test.cpp` and produces
`.pio/build/esp32_amoled_v2/firmware.bin`. It does not upload, erase, or
write to the board.

## Identify and back up the board first

The following Windows PowerShell commands are read-only with respect to flash,
but connecting esptool may reset the board and run a temporary RAM stub. Close
serial monitors first. Use a known data-capable USB cable and check the label on
the back of the device for V2. List ports before and after connecting it:

```powershell
$Pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
& $Pio device list
Get-CimInstance Win32_PnPEntity | Where-Object { $_.Name -match '\(COM\d+\)' } |
    Select-Object Name, PNPDeviceID
```

Select the newly appearing **board** COM port, not a Bluetooth port. If no port
appears, check the cable, power, USB driver and board's bootloader instructions.
Do not guess a port. The following creates a separate Python 3.12 environment
for esptool v5; choose a different unused directory if this one already exists.
Replace `COMx` with the identified port:

```powershell
$Tools = Join-Path $env:USERPROFILE "esp32_bringup_tools"
if (Test-Path -LiteralPath $Tools) { throw "Choose an unused tool directory: $Tools" }
py -3.12 -m venv $Tools
if ($LASTEXITCODE -ne 0) { throw "Tool environment creation failed." }
$EspPython = Join-Path $Tools "Scripts\python.exe"
& $EspPython -m pip install "esptool>=5,<6"
if ($LASTEXITCODE -ne 0) { throw "esptool installation failed." }
$Port = "COMx"
& $EspPython -m esptool --chip esp32s3 --port $Port read-mac
if ($LASTEXITCODE -ne 0) { throw "Chip identification failed." }
& $EspPython -m esptool --chip esp32s3 --port $Port flash-id
if ($LASTEXITCODE -ne 0) { throw "Flash identification failed." }
```

Confirm the output identifies an ESP32-S3 and note the detected flash size.
If identification fails, stop and resolve it before proceeding. The command
below reads the **entire detected flash** (`ALL`), not just an application
partition. It saves outside this repository and refuses to replace an existing
file. Keep the backup private: it may contain device settings or credentials.

```powershell
$BackupDir = Join-Path $env:USERPROFILE "esp32_factory_backups"
New-Item -ItemType Directory -Force -Path $BackupDir | Out-Null
$Backup = Join-Path $BackupDir ("factory-" + (Get-Date -Format "yyyyMMdd-HHmmss") + ".bin")
$ExpectedBytes = 16777216  # Only if flash-id reported 16 MB; otherwise adjust.
if (Test-Path -LiteralPath $Backup) { throw "Backup already exists: $Backup" }
& $EspPython -m esptool --chip esp32s3 --port $Port --baud 460800 read-flash 0 ALL $Backup
if ($LASTEXITCODE -ne 0) { throw "Flash backup failed; do not flash the board." }
Get-Item -LiteralPath $Backup | Select-Object FullName, Length
if ((Get-Item -LiteralPath $Backup).Length -ne $ExpectedBytes) {
    throw "Backup size differs from the identified flash; do not flash the board."
}
Get-FileHash -LiteralPath $Backup -Algorithm SHA256
```

Check that the byte length matches the size reported by `flash-id` (16 MB is
16,777,216 bytes). Preserve the file and its hash outside version control.
The hash records the saved file's integrity; it does not prove that the dump
can be restored.
If flash reading is blocked, the dump is incomplete, flash encryption or secure
boot is enabled, or restore requirements are unknown, stop: a dump alone may
not be restorable on another device or without device-specific keys/eFuses.
Do not erase, force, or upload anything until backup and recovery are verified
and explicitly approved.

References: [Waveshare board documentation](https://docs.waveshare.com/ESP32-S3-Touch-AMOLED-1.8),
[Waveshare Arduino setup](https://docs.waveshare.com/ESP32-S3-Touch-AMOLED-1.8/Arduino),
and [Espressif esptool commands](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/esptool/basic-commands.html).
