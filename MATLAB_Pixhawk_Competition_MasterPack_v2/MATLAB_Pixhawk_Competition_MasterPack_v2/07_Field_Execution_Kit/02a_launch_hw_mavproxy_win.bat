@echo off
REM ============================================================================
REM MATLAB x PIXHAWK — MAVProxy Dual-UDP Splitter (Windows)
REM Memecah 1 COM Port Radio/USB Pixhawk menjadi 2 port UDP simultan:
REM   - UDP 127.0.0.1:14550 -> QGroundControl / Mission Planner (Layar Kiri VIP)
REM   - UDP 127.0.0.1:14551 -> MATLAB run_competition_flight (Layar Kanan & Kontrol)
REM ============================================================================
setlocal
set COM_PORT=%1
set BAUD_RATE=%2
if "%COM_PORT%"=="" set COM_PORT=COM5
if "%BAUD_RATE%"=="" set BAUD_RATE=57600

echo [MAVPROXY] Membuka %COM_PORT% @ %BAUD_RATE% bps...
echo [MAVPROXY] Out 1 (QGC)    : udp:127.0.0.1:14550
echo [MAVPROXY] Out 2 (MATLAB) : udp:127.0.0.1:14551
echo [TIP] Pastikan pilih port MAVLink di Device Manager, BUKAN port SLCAN!
echo.

mavproxy.py --master=%COM_PORT% --baudrate=%BAUD_RATE% --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14551 --streamrate=20
pause
