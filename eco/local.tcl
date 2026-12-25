# Reuse the routed, pre-filler checkpoint, not the pre-route estimates.
read_db $::env(ORIGINAL_ODB)
set_routing_layers -signal Metal2-Metal4 -clock Metal2-Metal4
set block [ord::get_db_block]
if {[$block getDbUnitsPerMicron]!=1000 || ![design_is_routed]} {error "bad routed checkpoint"}
set_global_routing_layer_adjustment Metal2-Metal4 0.12
set changed {}
proc local_branch {tag netname driver loads moved x y orient} {
    global block changed
    set net [$block findNet $netname]
    if {$net eq "NULL" || [$net getWire] eq "NULL" || ![llength [$net getGuides]]} {error "no route on $netname"}
    odb::dbWire_destroy [$net getWire]
    agg17_branch $tag $netname $driver $loads $moved [expr {$x/1000.0}] [expr {$y/1000.0}]
    set inst [$block findInst agg17_$tag]
    $inst setOrient [dict get {N R0 FS MX} $orient]
    $inst setLocation $x $y
    lappend changed $netname agg17_${tag}_out
}
global_route -start_incremental
source branches.tcl
global_connect
check_placement -verbose
global_route -end_incremental -allow_congestion -congestion_iterations 50 -verbose
foreach key $changed {
    set n [$block findNet $key]
    puts "LOCAL $key guides=[llength [$n getGuides]] wire=[$n getWire]"
    if {![llength [$n getGuides]]} {error "missing guide $key"}
}
set loose {}
foreach n [$block getNets] {
    if {![$n isSpecial] && [llength [$n getITerms]]>1 && [$n getWire] eq "NULL"} {lappend loose [$n getName]}
}
if {[lsort $loose] ne [lsort $changed]} {error "unexpected unrouted nets: [llength $loose] [lrange $loose 0 15]"}
write_db local.odb
write_def local.def
puts "LOCAL ready: [llength $changed] branches to route"
