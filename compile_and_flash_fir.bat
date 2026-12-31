@echo off
cd /d "%~dp0"
echo =====================================================================
echo   Compiling 3-Tap FIR Co-Processor (fir_spi_top.v) in Quartus Prime
echo =====================================================================
"C:\intelFPGA_lite\20.1\quartus\bin64\quartus_sh.exe" --flow compile fir_coprocessor
if %ERRORLEVEL% NEQ 0 (
    echo [ERROR] Compilation failed!
    pause
    exit /b 1
)
echo.
echo =====================================================================
echo   Programming fir_coprocessor.sof onto Cyclone IV EP4CE6E22C8N
echo =====================================================================
"C:\intelFPGA_lite\20.1\quartus\bin64\quartus_pgm.exe" -m jtag -o "p;%~dp0output_files\fir_coprocessor.sof"
pause