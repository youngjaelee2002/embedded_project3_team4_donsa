@echo off
rem donsa v5: build zybo\v5 (v4.4 + camera without FIFO + pig number cards) -> fw\donsa_v5.elf
rem Log: build_v5_log.txt. Uses the same Vitis platform as v4 / camdirect (addresses SAME).
chcp 65001 >nul
set DONSA_ROOT=%~dp0
set DONSA_APP=donsa_v5
set DONSA_SRC=%~dp0zybo\v5
set VITIS=
for %%p in ("C:\AMDDesignTools\2025.2\Vitis\bin" "C:\VitisEmbedded\2025.2\Vitis\bin" "C:\Xilinx\2025.2\Vitis\bin") do if exist "%%~p\vitis.bat" set VITIS=%%~p
if not defined VITIS (echo vitis.bat not found - edit build_v5.cmd & pause & exit /b 1)
echo building v5 ... (log: %~dp0build_v5_log.txt)
cmd /c ""%VITIS%\vitis.bat" -s "%~dp0zybo\tools\build_vitis.py"" > "%~dp0build_v5_log.txt" 2>&1
set ELF=
for %%f in ("%~dp0vitis_ws\donsa_v5\build\*.elf") do set ELF=%%f
if not defined ELF (echo BUILD FAILED: no ELF. See build_v5_log.txt & pause & exit /b 1)
copy /Y "%ELF%" "%~dp0fw\donsa_v5.elf" >nul
echo OK: fw\donsa_v5.elf
findstr /C:"DONE" /C:"STOP" /C:"DDR (NOLOAD" /C:"OUTSIDE OCM" "%~dp0build_v5_log.txt"
pause
