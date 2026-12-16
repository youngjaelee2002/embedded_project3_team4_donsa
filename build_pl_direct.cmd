@echo off
rem camdirect: build the bitstream for the OV7670 WITHOUT FIFO -> fw\donsa_direct.bit
rem (hw\rtl\frontend_direct.v + camera_direct.v, hw\pins_direct.xdc). fw\donsa.bit untouched.
rem ~20-30 min. Log: build_pl_direct_log.txt
chcp 65001 >nul
set VIVADO=
for %%p in ("C:\AMDDesignTools\2025.2\Vivado\bin" "C:\Xilinx\2025.2\Vivado\bin" "C:\Xilinx\Vivado\2025.2\bin") do if exist "%%~p\vivado.bat" set VIVADO=%%~p
if not defined VIVADO (echo vivado.bat not found - edit build_pl_direct.cmd & pause & exit /b 1)
if not exist "%~dp0hw\vivado-boards-master" powershell -NoProfile -Command "Expand-Archive -Path '%~dp0tools\ddr\zybo_board_files.zip' -DestinationPath '%~dp0hw'"
for /f %%t in ('powershell -NoProfile -Command "Get-Date -Format yyyyMMdd_HHmmss"') do set STAMP=%%t
set OUT=%~dp0hw_out_direct_%STAMP%
echo building into %OUT% ... (log: %~dp0build_pl_direct_log.txt)
cmd /c ""%VIVADO%\vivado.bat" -mode batch -nojournal -log "%~dp0build_pl_direct_log.txt" -source "%~dp0hw\build.tcl" -tclargs "%OUT%" "C:/work/vivado-library" "-" "direct""
set BIT=%OUT%\vivado\donsa.runs\impl_1\donsa_wrapper.bit
if not exist "%BIT%" (echo BUILD FAILED: no bitstream. Send build_pl_direct_log.txt to Claude & pause & exit /b 1)
copy /Y "%BIT%" "%~dp0fw\donsa_direct.bit" >nul
echo OK: fw\donsa_direct.bit
python "%~dp0tools\compare_xsa.py" "%~dp0hw_out\donsa.xsa" "%OUT%\donsa.xsa"
pause
