# Run from a fresh build directory. No HW Manager, bitstream loading or flash.
set root [file normalize [file join [file dirname [info script]] ..]]
if {[file exists bench.dcp] || [file exists bench.bit]}  {error "Use a new build directory"}
set_param general.maxThreads 4
set sources [list $root/bench/nexys_bench.v $root/bench/fixture.v]
foreach f {agg_top agg_mac agg_transaction agg_link agg_steps port_ctl wire_engine port_store dispatch host_port port_pins wide_out} {
    lappend sources $root/src/$f.v
}
set options {}
foreach flag {FABRIC_LONG FABRIC_BANKS FABRIC_STREAM_RX FABRIC_SHARED_STORE AGG_SENSOR_FIXTURE} {
    lappend options -verilog_define $flag
}
read_verilog $sources
read_xdc $root/demo/nexys_sensors.xdc
synth_design -top nexys_bench -part xc7a100tcsg324-1 {*}$options
opt_design
place_design
phys_opt_design
route_design
report_route_status -file route.rpt
report_timing_summary -delay_type min_max -report_unconstrained -file timing.rpt
report_utilization -hierarchical -file utilization.rpt
report_io -file io.rpt
report_drc -file drc.rpt
foreach check {max min} {
    set path [get_timing_paths -delay_type $check -max_paths 1]
    if {[llength $path] == 0} {error "Missing $check path"}
    set slack [get_property SLACK $path]
    puts "Worst $check slack $slack ns"
    if {![string is double -strict $slack] || $slack < 0} {error "Failed $check timing"}
}
set_property BITSTREAM.CONFIG.UNUSEDPIN Pullnone [current_design]
write_checkpoint bench.dcp
write_bitstream bench.bit
