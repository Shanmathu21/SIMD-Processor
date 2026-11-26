# board_run.tcl - program the Zybo and start one program (xsct, no Vitis IDE)
# usage: xsct board_run.tcl <bitstream.bit> <ps7_init.tcl> <program.elf>
set bit  [lindex $argv 0]
set init [lindex $argv 1]
set elf  [lindex $argv 2]

connect -url tcp:127.0.0.1:3121
targets -set -nocase -filter {name =~ "APU*"}
if {[catch {rst -system}]} {
    after 1000; catch {rst -srst}; after 2000
    targets -set -nocase -filter {name =~ "APU*"}; rst -system
}
after 2000

# 1. bitstream into the PL
targets -set -nocase -filter {name =~ "xc7z*"}
fpga -file $bit
puts "STEP bitstream loaded"

# 2. ARM, DDR and clocks (settings from the hardware design)
targets -set -nocase -filter {name =~ "APU*"}
configparams force-mem-access 1
source $init
ps7_init
ps7_post_config
puts "STEP ps7_init done"

# 3. program into DDR and start it
targets -set -nocase -filter {name =~ "*A9*#0"}
dow $elf
configparams force-mem-access 0
con
puts "STEP program started"
