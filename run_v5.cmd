@echo off
rem donsa v5: fw\donsa_direct.bit + 16-bit DDR + fw\donsa_v5.elf, then the donsa viewer.
rem Usage: run_v5.cmd [COM]   (camera starts OFF as in v4: press v in the viewer)
set COM=%~1
if "%COM%"=="" set COM=COM3
if not exist "%~dp0fw\donsa_direct.bit" (echo fw\donsa_direct.bit missing & pause & exit /b 1)
if not exist "%~dp0fw\donsa_v5.elf" (echo fw\donsa_v5.elf missing: run build_v5.cmd first & pause & exit /b 1)
set XS=
for %%p in ("C:\AMDDesignTools\2025.2\Vitis\bin\xsdb.bat" "C:\VitisEmbedded\2025.2\Vitis\bin\xsdb.bat" "C:\Xilinx\2025.2\Vitis\bin\xsdb.bat") do if exist %%p set XS=%%p
if not defined XS (echo xsdb.bat not found - edit run_v5.cmd & pause & exit /b 1)
call %XS% "%~dp0run_ddr.tcl" 0 "%~dp0fw\donsa_v5.elf" "%~dp0fw\donsa_direct.bit"
start "donsa viewer" cmd /k python "%~dp0tools\donsa_viewer.py" %COM% 4000000 v5
pause
