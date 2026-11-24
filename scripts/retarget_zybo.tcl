# ============================================================================
# retarget_zybo.tcl - switch the mm_accel project from Zybo Z7-10 to the
#                     ORIGINAL Zybo (same xc7z010clg400-1 chip, different DDR)
#
# Why: the lab boards are original Zybo boards (JTAG serial 210279...).
#      With the Z7-10 DDR settings the DDR returns corrupted bits; with the
#      original Zybo preset (MT41K128M16 JT-125, 525 MHz, 512 MB) it tests clean.
#
# What it changes: ONLY the ZYNQ7 PS settings (DDR, MIO, clocks preset).
#      The accelerator blocks, AXI/DMA wiring and addresses are unchanged.
#
# Run with the project open, in the Vivado Tcl console:
#   source {D:/Chrome downloads/DSD/DSD/mm_accel/scripts/retarget_zybo.tcl}
# It rebuilds the bitstream and writes vivado/mm_system.xsa (~10-20 min).
# ============================================================================
set root   [file normalize [file join [file dirname [info script]] ..]]
set preset [file join $root boards zybo B.3 preset.xml]

# board files (list form so the space in "Chrome downloads" is kept)
set_param board.repoPaths [list [file join $root boards]]
set_property board_part_repo_paths [list [file join $root boards]] [current_project]
set_property board_part digilentinc.com:zybo:part0:1.0 [current_project]

# read every CONFIG.PCW_* value of the original Zybo preset
set fh [open $preset r]; set xml [read $fh]; close $fh
set cfg {}
foreach {all name value} [regexp -all -inline {user_parameter name="(CONFIG\.PCW_[A-Z0-9_]+)" value="([^"]*)"} $xml] {
    lappend cfg $name $value
}
puts "retarget_zybo: [expr {[llength $cfg] / 2}] PS7 preset values read"

open_bd_design [get_files mm_system.bd]
# IPs customised for the old board are locked after a board change:
# upgrading them re-associates them with the new board and unlocks them.
set locked [get_ips -quiet -filter {IS_LOCKED == 1}]
if {[llength $locked]} {
    puts "retarget_zybo: unlocking $locked"
    upgrade_ip $locked
}
open_bd_design [get_files mm_system.bd]
set ps7 [get_bd_cells processing_system7_0]
set_property -dict $cfg $ps7

# put back what the accelerator design needs (same as create_mm_bd.tcl)
set_property -dict [list \
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {100} \
    CONFIG.PCW_USE_M_AXI_GP0 {1} \
    CONFIG.PCW_USE_S_AXI_HP0 {1} \
    CONFIG.PCW_S_AXI_HP0_DATA_WIDTH {64} \
    CONFIG.PCW_USE_FABRIC_INTERRUPT {1} \
    CONFIG.PCW_IRQ_F2P_INTR {1} \
] $ps7

puts "retarget_zybo: DDR part = [get_property CONFIG.PCW_UIPARAM_DDR_PARTNO $ps7],\
 [get_property CONFIG.PCW_UIPARAM_DDR_FREQ_MHZ $ps7] MHz"

validate_bd_design
save_bd_design
generate_target all [get_files mm_system.bd]

# rebuild everything and export the hardware for Vitis
reset_run synth_1
launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] != "100%"} {
    puts "retarget_zybo: implementation did not finish - see the Design Runs tab"
    return
}
open_run impl_1
puts "retarget_zybo: WNS = [get_property SLACK [get_timing_paths -setup]] ns"
write_hw_platform -fixed -include_bit -force -file [file join $root vivado mm_system.xsa]
puts "retarget_zybo: DONE -> [file join $root vivado mm_system.xsa]"
