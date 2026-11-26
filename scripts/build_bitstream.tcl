# ============================================================================
# build_bitstream.tcl - synthesis, implementation, bitstream and the .xsa
# file for Vitis. Run with the project open:
#     source <root>/scripts/build_bitstream.tcl
# Output (in the open project's folder, <root>/vivado by default):
#     mm_system.xsa (bitstream included), utilization.txt, timing.txt
# ============================================================================
set out  [get_property DIRECTORY [current_project]]

reset_run synth_1
launch_runs synth_1 -jobs 4
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} { error "synthesis failed - see the synth_1 log" }

launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} { error "implementation failed - see the impl_1 log" }

open_run impl_1
report_utilization    -file [file join $out utilization.txt]
report_timing_summary -file [file join $out timing.txt]
write_hw_platform -fixed -include_bit -force -file [file join $out mm_system.xsa]

set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
puts "INFO: worst setup slack (WNS) = $wns ns  (must be >= 0)"
puts "INFO: hardware platform for Vitis: [file join $out mm_system.xsa]"
