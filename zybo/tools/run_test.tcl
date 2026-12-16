# B2 freeze bisection: same load sequence as run_zybo_ocm.tcl, then writes g_testOff before 'con'.
#   cd C:\work\v3_integrated_ocm\vitis_ws\donsa_v3
#   xsdb C:\work\v3_integrated_ocm\zybo\tools\run_test.tcl 0x03
# g_testOff bits: 0 Nucleo UART, 1 Uno UART, 2 camera (SCCB + video IRQ), 3 XADC, 4 event IRQ
set off [expr {[llength $argv] ? [lindex $argv 0] : 0}]
set app_dir [pwd]
set elf [lindex [glob -nocomplain [file join $app_dir build *.elf]] 0]
set bit [lindex [glob -nocomplain [file join $app_dir _ide bitstream *.bit]] 0]
set psinit [file join $app_dir _ide psinit ps7_init.tcl]
foreach {what path} [list ELF $elf bitstream $bit ps7_init $psinit] {
    if {$path eq "" || ![file exists $path]} {error "$what not found under $app_dir (cd to vitis_ws\\donsa_v3 first)"}
}
set nm [lindex [glob -nocomplain C:/AMDDesignTools/2025.2/gnu/aarch32/nt/gcc-arm-none-eabi/bin/arm-none-eabi-nm.exe \
                                   C:/AMDDesignTools/2025.2/Vitis/gnu/aarch32/nt/gcc-arm-none-eabi/bin/arm-none-eabi-nm.exe \
                                   C:/AMDDesignTools/2025.2/*/gnu/aarch32/nt/gcc-arm-none-eabi/bin/arm-none-eabi-nm.exe] 0]
if {$nm eq ""} {error "arm-none-eabi-nm not found"}
set addr ""
foreach line [split [exec $nm $elf] "\n"] {
    if {[llength $line] == 3 && [lindex $line 2] eq "g_testOff"} { set addr 0x[lindex $line 0] }
}
if {$addr eq ""} {error "g_testOff not in $elf (rebuild with the B2 hardware.c)"}
puts "ELF: $elf\nBIT: $bit\ng_testOff @ $addr = $off"
connect
targets -set -filter {name == "APU"}
rst -system
after 3000
targets -set -filter {name =~ "ARM Cortex-A9 MPCore #1*"}
catch {stop}
targets -set -filter {name =~ "xc7z020*"}
fpga -file $bit
targets -set -filter {name =~ "ARM Cortex-A9 MPCore #0*"}
catch {stop}
source $psinit
foreach version {1_0 2_0 3_0} {
    set init ps7_ddr_init_data_$version
    if {[llength [info procs $init]]} {
        rename $init ${init}_unused
        proc $init {} {}
    }
}
ps7_init
ps7_post_config
mwr -force 0xF8000008 0xDF0D
mask_write 0xF8000910 0x0000000F 0x00000008
mwr -force 0xF8000004 0x767B
puts [mrd -force 0xF8000910 1]
rst -processor
dow -clear $elf
verify $elf
mwr -force $addr $off
puts "g_testOff readback: [mrd -force $addr 1]"
con
disconnect
exit
