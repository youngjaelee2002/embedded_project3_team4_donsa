# Read the state of a frozen Zybo without halting the core (it cannot be halted on a bus hang).
#   cd C:\work\v3_integrated_ocm\vitis_ws\donsa_v3
#   xsdb ..\..\zybo\tools\diag_hang.tcl
# Symbol addresses are taken from build\donsa_v3.elf with arm-none-eabi-nm (Vitis install),
# so the script stays valid after a rebuild.
set elf [file normalize build/donsa_v3.elf]
set nm [lindex [glob -nocomplain C:/AMDDesignTools/2025.2/gnu/aarch32/nt/gcc-arm-none-eabi/bin/arm-none-eabi-nm.exe \
                                   C:/AMDDesignTools/2025.2/Vitis/gnu/aarch32/nt/gcc-arm-none-eabi/bin/arm-none-eabi-nm.exe \
                                   C:/AMDDesignTools/2025.2/*/gnu/aarch32/nt/gcc-arm-none-eabi/bin/arm-none-eabi-nm.exe] 0]
array set sym {}
if {$nm ne "" && [file exists $elf]} {
    foreach line [split [exec $nm $elf] "\n"] {
        if {[llength $line] == 3} { set sym([lindex $line 2]) 0x[lindex $line 0] }
    }
} else {
    puts "nm not found: using the addresses of the 19:48 build"
    array set sym {xTickCount 0x2c360 alive 0x2c1e4 cnnRuns 0x2c20c audioLost 0x2c220 cameraOn 0x2c1e0 pxCurrentTCB 0x2c478}
}
proc rd {addr {n 1}} {
    if {[catch {mrd -force -value $addr $n} v]} { return "ERR($v)" }
    return $v
}
proc hex {l} { set o {}; foreach x $l { if {[string is integer $x]} { lappend o [format 0x%08X $x] } else { lappend o $x } }; return $o }
connect
targets -set -filter {name =~ "APU*"}
puts "==== donsa hang diagnosis [clock format [clock seconds] -format %H:%M:%S]"
foreach s {xTickCount} {
    if {[info exists sym($s)]} {
        set a [rd $sym($s)]; after 1000; set b [rd $sym($s)]
        puts [format "%-12s %s -> %s  (ms since boot; same = OS frozen)" $s [hex $a] [hex $b]]
    }
}
if {[info exists sym(alive)]} {
    set v [rd $sym(alive) 8]
    puts "alive        audio video sensor cnn fusion rx display log = $v"
}
foreach s {cnnRuns audioLost videoFrames videoDropped cameraOn} {
    if {[info exists sym($s)]} { puts [format "%-12s %s" $s [rd $sym($s)]] }
}
if {[info exists sym(pxCurrentTCB)]} {
    set tcb [rd $sym(pxCurrentTCB)]
    set name ""
    foreach w [rd [expr {$tcb + 0x34}] 4] {
        if {![string is integer $w]} break
        for {set k 0} {$k < 4} {incr k} { set c [expr {($w >> (8*$k)) & 0xff}]; if {$c == 0} break; append name [format %c $c] }
    }
    puts "current task [hex $tcb] \"$name\""
}
puts "CPU0 PC samples (DBGPCSR, APB-AP 0x80090084):"
for {set i 0} {$i < 5} {incr i} {
    if {[catch {mrd -force -value -address-space AP1 0x80090084} pc]} { puts "  ERR $pc"; break }
    puts "  [hex $pc]"
    after 50
}
puts "==== end (send all of this)"
