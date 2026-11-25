# ============================================================================
# run_all_tests.tcl - runs every testbench in xsim and prints a summary
# Run with the project open:   source <root>/scripts/run_all_tests.tcl
# ============================================================================
set tbs {
    tb_mm_transpose_feed
    tb_mm_pe_array
    tb_mm_writeback
    tb_mm_axis_loader
    tb_mm_axis_unloader
    tb_mm_axil_regs
    tb_mm_accel_system
    tb_mm_prog_system
}
set proj    [current_project]
set simlog  [file join [get_property DIRECTORY $proj] "[get_property NAME $proj].sim" sim_1 behav xsim simulate.log]
set summary {}

foreach tb $tbs {
    puts "\n================ $tb ================"
    set_property top $tb [get_filesets sim_1]
    set_property top_lib xil_defaultlib [get_filesets sim_1]
    update_compile_order -fileset sim_1
    if {[catch {launch_simulation -simset sim_1 -mode behavioral} msg]} {
        lappend summary [format "%-22s COMPILE/ELAB ERROR - see Tcl console" $tb]
        catch {close_sim -force}
        continue
    }
    close_sim -force
    set result "no RESULT line (check log)"
    if {[file exists $simlog]} {
        set fh [open $simlog r]
        foreach line [split [read $fh] "\n"] {
            if {[string match "*RESULT:*" $line]} { set result [string trim $line] }
        }
        close $fh
    }
    lappend summary [format "%-22s %s" $tb $result]
}

puts "\n======================== TEST SUMMARY ========================"
foreach s $summary { puts "  $s" }
puts "=============================================================="
set_property top tb_mm_accel_system [get_filesets sim_1]
