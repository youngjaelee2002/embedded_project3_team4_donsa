# Run the OCM-only application with JTAG (DDR is never initialised: broken A9 line).
# Copy this file into the Vitis application folder (the one that holds _ide/ and build/),
# then:  xsdb run_zybo_ocm.tcl
# Based on the teammate's verified script; only the file names are found with glob.
set app_dir [file dirname [file normalize [info script]]]
set elf [lindex [glob -nocomplain [file join $app_dir build *.elf]] 0]
set bit [lindex [glob -nocomplain [file join $app_dir _ide bitstream *.bit]] 0]
set psinit [file join $app_dir _ide psinit ps7_init.tcl]
foreach {what path} [list ELF $elf bitstream $bit ps7_init $psinit] {
    if {$path eq "" || ![file exists $path]} {error "$what not found under $app_dir (build the app in Vitis first)"}
}
puts "ELF: $elf\nBIT: $bit"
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
puts "OCM ELF verified with DDR initialization skipped"
con
disconnect
exit
