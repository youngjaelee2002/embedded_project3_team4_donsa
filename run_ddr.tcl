# run_ddr.tcl - load the Zybo with the DDR switched ON in 16-bit mode (first DDR chip, 512 MB).
#   xsdb run_ddr.tcl [g_testOff] [elf] [bit]
#   defaults: g_testOff 0, elf fw/donsa_v4.elf, bit fw/donsa.bit (v4.4: fw/donsa_rck.bit = spare)
# Differences to run.tcl (OCM-only build):
#   - fw/ps7_init_ddr16.tcl, run completely (DDR initialised, 16-bit, see ddr16_check)
#   - no 0x400 needed: the DDR answers, so speculative accesses cannot hang the bus
#   - the address of g_testOff is read from the ELF symbol table (no fixed address)
set d [file dirname [file normalize [info script]]]
set off [expr {[llength $argv] > 0 ? [lindex $argv 0] : 0}]
set elf [expr {[llength $argv] > 1 ? [file normalize [lindex $argv 1]] : [file join $d fw donsa_v4.elf]}]
if {![file exists $elf]} { puts "ELF not found: $elf"; exit 1 }
set bit [expr {[llength $argv] > 2 ? [file normalize [lindex $argv 2]] : [file join $d fw donsa.bit]}]
if {![file exists $bit]} { puts "bitstream not found: $bit"; exit 1 }
puts "bitstream: $bit"

# ELF32 little-endian symbol lookup (symtab section), returns the address or ""
proc elf_symbol {path name} {
    set f [open $path rb]; set data [read $f]; close $f
    binary scan $data @32iu1 shoff
    binary scan $data @46su1su1su1 shentsize shnum shstrndx
    for {set i 0} {$i < $shnum} {incr i} {
        binary scan $data @[expr {$shoff + $i * $shentsize + 4}]iu1 type
        if {$type != 2} continue                                    ;# SHT_SYMTAB
        binary scan $data @[expr {$shoff + $i * $shentsize + 16}]iu1iu1iu1 off size link
        binary scan $data @[expr {$shoff + $link * $shentsize + 16}]iu1iu1 stroff strsize
        binary scan $data @${stroff}a${strsize} strtab                ;# string table, scanned once
        binary scan $data @${off}a${size} symtab
        set want "$name\x00"
        set n [string length $want]
        for {set p 0} {$p < $size} {incr p 16} {
            binary scan $symtab @${p}iu1iu1 nameoff value
            if {[string equal [string range $strtab $nameoff [expr {$nameoff + $n - 1}]] $want]} {
                return [format 0x%08X $value]
            }
        }
    }
    return ""
}
set addr [elf_symbol $elf g_testOff]
if {$addr eq ""} { puts "g_testOff not found in $elf"; exit 1 }
puts "ELF $elf, g_testOff @ $addr = $off"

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
source [file join $d fw ps7_init_ddr16.tcl]
ps7_init
ps7_post_config
mwr -force 0xF8000008 0xDF0D
mask_write 0xF8000910 0x0000000F 0x00000008
mwr -force 0xF8000004 0x767B
puts [format "DDR mode status = 0x%08X (1 = DDR running)" [mrd -force -value 0xF8006054 1]]
rst -processor
dow -clear $elf
verify $elf
mwr -force $addr $off
puts "g_testOff readback: [mrd -force $addr 1]"
con
disconnect
exit
