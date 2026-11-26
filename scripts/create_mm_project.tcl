# ============================================================================
# create_mm_project.tcl - Vivado project for the matrix-multiply accelerator
#
# Usage (Vivado Tcl console, keep the folder on a short ASCII path, e.g. C:/mm_accel):
#     source C:/mm_accel/scripts/create_mm_project.tcl
#
# What it does
#   1. creates project  <root>/vivado/mm_accel.xpr  for the board below
#   2. adds the RTL blocks (rtl/*.v) and the testbenches (tb/*)
#   3. builds the block design (scripts/create_mm_bd.tcl) if the Digilent
#      board files are found
#
# Board: the PS7 DDR settings come from the board preset and MUST match the
# real board, otherwise DDR returns corrupted data and software crashes.
#   zybo        original Zybo   (JTAG cable "Digilent Zybo", 512 MB DDR)  <- default
#   zybo-z7-10  Zybo Z7-10      (JTAG cable "Digilent Zybo Z7", 1 GB DDR)
# To change it:  set mm_board zybo-z7-10   before sourcing this script.
#
# Project folder: <root>/vivado by default; to build into another folder,
#     set mm_proj_dir C:/mm_accel/vivado_new   before sourcing this script.
# The script REFUSES to run if that folder already exists, so a tested project
# (its .xpr, runs and bitstream) is never overwritten by create_project -force.
# ============================================================================
set root      [file normalize [file join [file dirname [info script]] ..]]
if {[info exists mm_proj_dir]} {
    set proj_dir [file normalize $mm_proj_dir]
} else {
    set proj_dir [file join $root vivado]
}
set part      xc7z010clg400-1
if {![info exists mm_board]} { set mm_board zybo }

if {[file exists $proj_dir]} {
    error "$proj_dir already exists - not overwriting it. Rename/move it, or set mm_proj_dir to a new folder."
}

# Board files shipped in <root>/boards (Digilent vivado-boards "new/board_files")
if {[file isdirectory [file join $root boards]]} {
    set_param board.repoPaths [list [file join $root boards]]
}

create_project mm_accel $proj_dir -part $part -force

set bp [lindex [lsort [get_board_parts -quiet "digilentinc.com:${mm_board}:*"]] end]
if {$bp ne ""} {
    set_property board_part $bp [current_project]
    puts "INFO: using board part $bp"
}

# ---------------- design sources: one file per block
add_files -norecurse [glob [file join $root rtl *.v]]
update_compile_order -fileset sources_1

# ---------------- simulation sources
add_files -fileset sim_1 -norecurse [glob [file join $root tb *.v] [file join $root tb *.sv]]
set_property top tb_mm_accel_system [get_filesets sim_1]
set_property top_lib xil_defaultlib [get_filesets sim_1]
set_property -name {xsim.simulate.runtime} -value {100ms} -objects [get_filesets sim_1]
update_compile_order -fileset sim_1

# ---------------- block design
if {$bp ne ""} {
    source [file join $root scripts create_mm_bd.tcl]
} else {
    puts ""
    puts "******************************************************************"
    puts " Board files for '$mm_board' not found, block design NOT created."
    puts " The PS7 DDR settings come from the board preset, so install them:"
    puts "   1. download https://github.com/Digilent/vivado-boards (Code > ZIP)"
    puts "   2. copy the folder  new/board_files/$mm_board  into"
    puts "        C:/Xilinx/Vivado/2020.1/data/boards/board_files/   (then restart Vivado)"
    puts "      or into  $root/boards/"
    puts "   3. source this script again."
    puts " Simulation of all testbenches works without board files."
    puts "******************************************************************"
}

puts "INFO: project ready: [file join $proj_dir mm_accel.xpr]"
puts "INFO: run all testbenches with:  source [file join $root scripts run_all_tests.tcl]"
