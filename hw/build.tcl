# vivado -mode batch -source build.tcl -tclargs <ascii_output_directory> [ip_repo] [extra.xdc] [direct]
set here [file dirname [file normalize [info script]]]
# v4.4: Digilent board files unzipped next to this script (build_pl_rck.cmd does it) are used
# if Vivado has none installed
foreach brepo [list [file join $here vivado-boards-master new board_files]] {
    if {[file isdirectory $brepo]} { set_param board.repoPaths [list $brepo]; puts "board files: $brepo" }
}
# v3 (HDMI + runtime RCK + robust camera mode + AXI timer IRQ for FreeRTOS): defaults so that a plain `source build.tcl` works.
set default_out  C:/work/v3_integrated_ocm/hw_out
set default_repo C:/work/vivado-library
if {![info exists argv]} {set argv {}}
set out [expr {[llength $argv] ? [file normalize [lindex $argv 0]] : $default_out}]
file mkdir $out
create_project donsa [file join $out vivado] -part xc7z020clg400-1
# Digilent board preset provides DDR and MIO for the physical board.
set candidates [get_board_parts -quiet *zybo-z7-20*]
if {![llength $candidates]} {error "Install Digilent Zybo Z7-20 board files before export"}
set_property board_part [lindex $candidates end] [current_project]
# v4.4: the package keeps the RTL in hw/rtl (the dev PC had it one level up)
set rtl_dir [expr {[file isdirectory [file join $here rtl]] ? [file join $here rtl] : [file join $here .. rtl]}]
add_files [glob [file join $rtl_dir *.v]]
# camdirect: 4th argument "direct" = OV7670 without FIFO (frontend_direct.v, pins_direct.xdc)
set variant [expr {[llength $argv] > 3 ? [lindex $argv 3] : ""}]
set direct [expr {$variant eq "direct"}]
add_files -fileset constrs_1 [file join $here [expr {$direct ? "pins_direct.xdc" : "pins.xdc"}]]
puts "CHECK variant: [expr {$direct ? {direct camera (no FIFO)} : {FIFO camera}}]"
# v4.4: optional extra constraints (3rd argument), e.g. rck_drive.xdc
if {[llength $argv] > 2 && [lindex $argv 2] ne "" && [lindex $argv 2] ne "-"} {
    add_files -fileset constrs_1 [file normalize [lindex $argv 2]]
    puts "CHECK extra constraints: [file normalize [lindex $argv 2]]"
}
set repo [expr {[llength $argv]>1 ? [file normalize [lindex $argv 1]] : $default_repo}]
set use_hdmi [file exists [file join $repo ip rgb2dvi component.xml]]
if {$use_hdmi} {
    set_property ip_repo_paths [list $repo] [current_project]
    update_ip_catalog
    puts "CHECK HDMI enabled, IP repo = $repo, rgb2dvi = [get_ipdefs -quiet *rgb2dvi*]"
} else {
    puts "WARNING: rgb2dvi not found under $repo -> building WITHOUT HDMI"
}
create_bd_design donsa
proc ip {name vlnv cfg} {
    set cell [create_bd_cell -type ip -vlnv $vlnv $name]
    if {[llength $cfg]} {set_property -dict $cfg $cell}
}
proc net {args} {connect_bd_net {*}[lmap item $args {get_bd_pins $item}]}
proc iface {a b} {connect_bd_intf_net [get_bd_intf_pins $a] [get_bd_intf_pins $b]}
proc signal {port dir cellpin {width 1}} {
    if {$width>1} {
        set x [create_bd_port -dir $dir -from [expr {$width-1}] -to 0 $port]
    } else {set x [create_bd_port -dir $dir $port]}
    connect_bd_net $x [get_bd_pins $cellpin]
}
# Make an interface pin external and name the new port (works whatever the command returns).
proc external_intf {pin name} {
    set before [get_bd_intf_ports -quiet]
    make_bd_intf_pins_external [get_bd_intf_pins $pin]
    foreach port [get_bd_intf_ports -quiet] {
        if {[lsearch -exact $before $port]<0} {set_property name $name $port; return $port}
    }
    error "external port for $pin was not created"
}
ip ps xilinx.com:ip:processing_system7:5.5 {}
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 -config {make_external "FIXED_IO, DDR" apply_board_preset "1"} [get_bd_cells ps]
set_property -dict {CONFIG.PCW_USE_M_AXI_GP0 1 CONFIG.PCW_USE_S_AXI_HP0 1 CONFIG.PCW_USE_FABRIC_INTERRUPT 1 CONFIG.PCW_IRQ_F2P_INTR 1 CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ 100} [get_bd_cells ps]
ip reset xilinx.com:ip:proc_sys_reset:5.0 {}
ip high xilinx.com:ip:xlconstant:1.1 {CONFIG.CONST_VAL 1}
ip keep xilinx.com:ip:xlconstant:1.1 {CONFIG.CONST_WIDTH 4 CONFIG.CONST_VAL 15}
net ps/FCLK_CLK0 reset/slowest_sync_clk ps/M_AXI_GP0_ACLK ps/S_AXI_HP0_ACLK
net ps/FCLK_RESET0_N reset/ext_reset_in
set_property CONFIG.C_EXT_RESET_HIGH 0 [get_bd_cells reset]
net high/dout reset/dcm_locked
ip registers xilinx.com:ip:axi_gpio:2.0 {CONFIG.C_IS_DUAL 1 CONFIG.C_GPIO_WIDTH 32 CONFIG.C_GPIO2_WIDTH 32 CONFIG.C_ALL_OUTPUTS 1 CONFIG.C_ALL_INPUTS_2 1}
ip nucleo xilinx.com:ip:axi_uartlite:2.0 {CONFIG.C_BAUDRATE 115200}
ip uno xilinx.com:ip:axi_uartlite:2.0 {CONFIG.C_BAUDRATE 115200}
ip sccb xilinx.com:ip:axi_iic:2.1 {}
ip timebase xilinx.com:ip:axi_timer:2.0 {CONFIG.enable_timer2 1}
ip monitor xilinx.com:ip:axi_gpio:2.0 {CONFIG.C_IS_DUAL 1 CONFIG.C_GPIO_WIDTH 32 CONFIG.C_GPIO2_WIDTH 32 CONFIG.C_ALL_OUTPUTS 1 CONFIG.C_ALL_INPUTS_2 1}
ip xadc xilinx.com:ip:xadc_wiz:3.3 {CONFIG.INTERFACE_SELECTION Enable_AXI CONFIG.XADC_STARUP_SELECTION channel_sequencer CONFIG.SEQUENCER_MODE Continuous}
set adc_props [list_property [get_bd_cells xadc]]
foreach ch {7 14} {
    set property CONFIG.CHANNEL_ENABLE_VAUXP${ch}_VAUXN${ch}
    if {[lsearch -exact $adc_props $property]<0} {
        error "XADC channel property not found: $property; inspect list_property [get_bd_cells xadc]"
    }
    set_property $property true [get_bd_cells xadc]
}
foreach dma {audio video} {ip $dma xilinx.com:ip:axi_dma:7.1 {CONFIG.c_include_sg 0 CONFIG.c_include_mm2s 0 CONFIG.c_sg_length_width 19 CONFIG.c_s_axis_s2mm_tdata_width 32}}
if {$use_hdmi} {
    ip ctrl xilinx.com:ip:smartconnect:1.0 {CONFIG.NUM_SI 1 CONFIG.NUM_MI 10}
} else {ip ctrl xilinx.com:ip:smartconnect:1.0 {CONFIG.NUM_SI 1 CONFIG.NUM_MI 9}}
ip mem xilinx.com:ip:smartconnect:1.0 {CONFIG.NUM_SI 2 CONFIG.NUM_MI 1}
iface ps/M_AXI_GP0 ctrl/S00_AXI
iface ctrl/M00_AXI registers/S_AXI
iface ctrl/M01_AXI nucleo/S_AXI
iface ctrl/M02_AXI uno/S_AXI
iface ctrl/M03_AXI sccb/S_AXI
iface ctrl/M04_AXI timebase/S_AXI
iface ctrl/M05_AXI xadc/s_axi_lite
iface ctrl/M06_AXI audio/S_AXI_LITE
iface ctrl/M07_AXI video/S_AXI_LITE
iface ctrl/M08_AXI monitor/S_AXI
iface audio/M_AXI_S2MM mem/S00_AXI
iface video/M_AXI_S2MM mem/S01_AXI
iface mem/M00_AXI ps/S_AXI_HP0
foreach cell {registers nucleo uno sccb timebase xadc monitor} {
    net ps/FCLK_CLK0 $cell/s_axi_aclk
    net reset/peripheral_aresetn $cell/s_axi_aresetn
}
foreach cell {ctrl mem} {
    net ps/FCLK_CLK0 $cell/aclk
    net reset/interconnect_aresetn $cell/aresetn
}
foreach cell {audio video} {
    net ps/FCLK_CLK0 $cell/s_axi_lite_aclk $cell/m_axi_s2mm_aclk
    net reset/peripheral_aresetn $cell/axi_resetn
    if {$cell eq "video" && [llength [get_bd_pins -quiet $cell/s_axis_s2mm_tkeep]]} {net keep/dout $cell/s_axis_s2mm_tkeep}
}
create_bd_cell -type module -reference [expr {$direct ? "frontend_direct" : "frontend"}] front
net ps/FCLK_CLK0 front/clk
net reset/peripheral_aresetn front/resetn
net registers/gpio_io_o front/ctl
net registers/gpio2_io_i front/status
ip audio_fifo xilinx.com:ip:axis_data_fifo:2.0 {CONFIG.FIFO_DEPTH 4096 CONFIG.TDATA_NUM_BYTES 4 CONFIG.HAS_TLAST 1 CONFIG.HAS_TKEEP 1}
net ps/FCLK_CLK0 audio_fifo/s_axis_aclk
net reset/peripheral_aresetn audio_fifo/s_axis_aresetn
net keep/dout audio_fifo/s_axis_tkeep
foreach s {tdata tvalid tlast tready} {
    net front/a_$s audio_fifo/s_axis_$s
    net front/v_$s video/s_axis_s2mm_$s
}
iface audio_fifo/M_AXIS audio/S_AXIS_S2MM
net monitor/gpio_io_o front/monitor_ctl
net monitor/gpio2_io_i front/event_latency
signal alarm_led O front/alarm_led
if {$direct} {
    foreach p {mic_l mic_r mic_b cam_vsync cam_href cam_pclk urgent_event} {signal $p I front/$p}
    foreach p {mic_sck mic_ws cam_xclk} {signal $p O front/$p}
} else {
    foreach p {mic_l mic_r mic_b cam_vsync urgent_event} {signal $p I front/$p}
    foreach p {mic_sck mic_ws cam_rck cam_wrst cam_rrst cam_oe cam_wr} {signal $p O front/$p}
}
signal cam_d I front/cam_d 8
foreach n {nucleo uno} {signal ${n}_tx O $n/tx; signal ${n}_rx I $n/rx}
external_intf sccb/IIC sccb
foreach {ch label} {7 gas2 14 gas135} {
    set pair [get_bd_intf_pins -quiet xadc/Vaux$ch]
    if {[llength $pair]} {
        external_intf xadc/Vaux$ch $label
    } else {
        signal ${label}_p I xadc/vauxp$ch
        signal ${label}_n I xadc/vauxn$ch
    }
}
# IRQ 0-4 as before; 5 = AXI timer interrupt (needed by the FreeRTOS BSP, same as the verified CNN build)
ip irqs xilinx.com:ip:xlconcat:2.1 {CONFIG.NUM_PORTS 6}
foreach {index src} {0 nucleo/interrupt 1 uno/interrupt 2 audio/s2mm_introut 3 video/s2mm_introut 4 front/event_irq 5 timebase/interrupt} {
    net $src irqs/In$index
}
net irqs/dout ps/IRQ_F2P
if {$use_hdmi} {
    ip displayctl xilinx.com:ip:axi_gpio:2.0 {CONFIG.C_GPIO_WIDTH 32 CONFIG.C_ALL_OUTPUTS 1}
    iface ctrl/M09_AXI displayctl/S_AXI
    net ps/FCLK_CLK0 displayctl/s_axi_aclk
    net reset/peripheral_aresetn displayctl/s_axi_aresetn
    ip pixel xilinx.com:ip:clk_wiz:6.0 {CONFIG.PRIM_IN_FREQ 100 CONFIG.CLKOUT1_REQUESTED_OUT_FREQ 25.2 CONFIG.CLKOUT2_USED true CONFIG.CLKOUT2_REQUESTED_OUT_FREQ 126.0 CONFIG.USE_RESET false}
    net ps/FCLK_CLK0 pixel/clk_in1
    create_bd_cell -type module -reference display panel
    net ps/FCLK_CLK0 panel/sys_clk
    net pixel/clk_out1 panel/pixel_clk
    net reset/peripheral_aresetn panel/resetn
    net displayctl/gpio_io_o panel/control
    ip dvi digilentinc.com:ip:rgb2dvi:1.4 {CONFIG.kGenerateSerialClk false CONFIG.kRstActiveHigh false}
    net panel/rgb dvi/vid_pData
    net panel/de dvi/vid_pVDE
    net panel/hsync dvi/vid_pHSync
    net panel/vsync dvi/vid_pVSync
    net pixel/clk_out1 dvi/PixelClk
    net pixel/clk_out2 dvi/SerialClk
    net reset/peripheral_aresetn dvi/aRst_n
    external_intf dvi/TMDS hdmi
    add_files -fileset constrs_1 [file join $here hdmi.xdc]
}
assign_bd_address
# v4.4: pin the PL address map to the one of the shipped hw_out/donsa.xsa, so a rebuilt
# bitstream fits the already built firmware even if the HDMI IP (vivado-library) is missing
set pinned {audio 0x40400000 video 0x40410000 displayctl 0x41200000 monitor 0x41210000
            registers 0x41220000 sccb 0x41600000 timebase 0x42800000 nucleo 0x42C00000
            uno 0x42C10000 xadc 0x43C00000}
set tmp 0x70000000                     ;# pass 1: move them out of the way (no overlap in pass 2)
foreach {cell base} $pinned {
    foreach seg [get_bd_addr_segs -quiet ps/Data/SEG_${cell}_*] {
        set_property offset [format 0x%08X $tmp] $seg
        set tmp [expr {$tmp + 0x00100000}]
    }
}
foreach {cell base} $pinned {          ;# pass 2: final addresses
    foreach seg [get_bd_addr_segs -quiet ps/Data/SEG_${cell}_*] {
        set_property offset $base $seg
        puts "CHECK address $cell = [get_property offset $seg]"
    }
}
validate_bd_design
puts "CHECK reset C_EXT_RESET_HIGH = [get_property CONFIG.C_EXT_RESET_HIGH [get_bd_cells reset]] (must be 0 for FCLK_RESET0_N)"
save_bd_design
set wrapper [make_wrapper -files [get_files donsa.bd] -top]
add_files -norecurse $wrapper
set_property top donsa_wrapper [current_fileset]
launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {error "Implementation failed"}
write_hw_platform -fixed -include_bit -force -file [file join $out donsa.xsa]

# ---- Vitis platform: device-tree patch for the FreeRTOS tick (Zynq TTC0) -------------------
# Same content as the verified zynq_ttc0.dtsi, but the PL entries of the address map are
# taken from the addresses assigned above, so the HDMI control GPIO (displayctl) is included
# and nothing goes stale if Vivado assigns different offsets.
if {[catch {
    set pl {}
    foreach seg [lsort [get_bd_addr_segs -quiet ps/Data/SEG_*]] {
        set name [get_property NAME $seg]
        if {![regexp {^SEG_(.+)_[^_]+$} $name -> inst]} continue
        set off [expr {[get_property OFFSET $seg]}]
        set rng [get_property RANGE $seg]
        if {[regexp {^([0-9]+)K$} $rng -> k]} {set rng [expr {$k * 1024}]} \
        elseif {[regexp {^([0-9]+)M$} $rng -> m]} {set rng [expr {$m * 1048576}]} \
        else {set rng [expr {$rng}]}
        lappend pl [format "\t\t\t      <0x%08x &%s 0x%08x 0x%x>, " $off $inst $off $rng]
    }
    set ps_entries {
			      <0xf8008000 &ps7_afi_0 0xf8008000 0x1000>, 
			      <0xf8009000 &ps7_afi_1 0xf8009000 0x1000>, 
			      <0xf800a000 &ps7_afi_2 0xf800a000 0x1000>, 
			      <0xf800b000 &ps7_afi_3 0xf800b000 0x1000>, 
			      <0xf8800000 &coresight 0xf8800000 0x100000>, 
			      <0xf8006000 &mc 0xf8006000 0x1000>, 
			      <0xf8007000 &devcfg 0xf8007000 0x100>, 
			      <0xf8004000 &ps7_dma_ns 0xf8004000 0x1000>, 
			      <0xf8003000 &dmac_s 0xf8003000 0x1000>, 
			      <0xe000b000 &gem0 0xe000b000 0x1000>, 
			      <0xf8f00200 &global_timer 0xf8f00200 0x100>, 
			      <0xe000a000 &gpio0 0xe000a000 0x1000>, 
			      <0xf8900000 &ps7_gpv_0 0xf8900000 0x100000>, 
			      <0xf8f01000 &intc 0xf8f01000 0x1000>, 
			      <0xe0200000 &ps7_iop_bus_config_0 0xe0200000 0x1000>, 
			      <0xf8f02000 &L2 0xf8f02000 0x1000>, 
			      <0xf800c000 &ps7_ocmc_0 0xf800c000 0x1000>, 
			      <0xf8891000 &ps7_pmu_0 0xf8891000 0x1000>, 
			      <0xe000d000 &qspi 0xe000d000 0x1000>, 
			      <0xfc000000 &ps7_qspi_linear_0_memory 0xfc000000 0x1000000>, 
			      <0xf8f00000 &ps7_scuc_0 0xf8f00000 0xfd>, 
			      <0xf8f00600 &scutimer 0xf8f00600 0x20>, 
			      <0xf8f00620 &scuwdt 0xf8f00620 0xe0>, 
			      <0xe0100000 &sdhci0 0xe0100000 0x1000>, 
			      <0xf8000000 &slcr 0xf8000000 0x1000>, 
			      <0xe0001000 &uart1 0xe0001000 0x1000>, 
			      <0xe0002000 &usb0 0xe0002000 0x1000>, 
			      <0xf8007100 &adc 0xf8007100 0x21>,
                      <0xf8001000 &ttc0 0xf8001000 0x1000>;}
    set f [open [file join $out zynq_ttc0.dtsi] w]
    puts $f "// Built-in Zynq TTC0 (FreeRTOS tick) + processor address map. Generated by build.tcl."
    puts $f "&ttc0 \{\n    status = \"okay\";\n    xlnx,ip-name = \"ps7_ttc\";\n    xlnx,name = \"ps7_ttc_0\";\n    xlnx,clock-freq = <0x69f6bcb>;\n    xlnx,ttc-clk0-clksrc = \"CPU_1X\";\n\};\n"
    puts $f "/ \{\n    cpus-a9@0 \{\n        address-map = <0xf0000000 &amba 0xf0000000 0x10000000>, "
    puts $f "\t\t\t      <0x00100000 &ps7_ddr_0_memory 0x00100000 0x3FF00000>, "
    puts $f "\t\t\t      <0x0 &ps7_ram_0_memory 0x0 0x30000>, "
    puts $f "\t\t\t      <0xffff0000 &ps7_ram_1_memory 0xffff0000 0xfe00>, "
    foreach line $pl {puts $f $line}
    puts -nonewline $f [string trimleft $ps_entries "\n"]
    puts $f "\n    \};\n\};"
    close $f
    puts "DTSI written: [file join $out zynq_ttc0.dtsi] ([llength $pl] PL segments)"
} msg]} {
    puts "WARNING: dtsi generation failed ($msg). Use vitis/zynq_ttc0.dtsi and add the displayctl line by hand."
}
