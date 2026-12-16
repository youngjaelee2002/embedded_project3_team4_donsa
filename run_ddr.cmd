@echo off
rem donsa v4: load the Zybo with the DDR ON (16-bit mode) and open the viewer.
rem Usage: run_ddr.cmd [g_testOff] [COM] [elf] [baud] [bit]
rem   run_ddr.cmd                         v4 firmware (fw\donsa_v4.elf), COM3, 4000000 (v4.3)
rem   run_ddr.cmd 0 COM3 fw\donsa_v3.elf 115200   test: old firmware with the DDR switched on
rem   run_ddr.cmd 0 COM3 fw\donsa_v4.elf 4000000 fw\donsa_rck.bit   v4.4 spare bitstream
set OFF=%~1
if "%OFF%"=="" set OFF=0
set COM=%~2
if "%COM%"=="" set COM=COM3
set ELF=%~3
if "%ELF%"=="" set ELF=%~dp0fw\donsa_v4.elf
set BAUD=%~4
if "%BAUD%"=="" set BAUD=4000000
set BIT=%~5
if "%BIT%"=="" set BIT=%~dp0fw\donsa.bit
set XS=
for %%p in ("C:\AMDDesignTools\2025.2\Vitis\bin\xsdb.bat" "C:\VitisEmbedded\2025.2\Vitis\bin\xsdb.bat" "C:\Xilinx\2025.2\Vitis\bin\xsdb.bat") do if exist %%p set XS=%%p
if not defined XS (echo xsdb.bat not found - edit run_ddr.cmd & pause & exit /b 1)
call %XS% "%~dp0run_ddr.tcl" %OFF% "%ELF%" "%BIT%"
rem cmd /k keeps the viewer window open if it stops with an error
start "donsa viewer" cmd /k python "%~dp0tools\donsa_viewer.py" %COM% %BAUD%
pause
