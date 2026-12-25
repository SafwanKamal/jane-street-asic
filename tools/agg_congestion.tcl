# Dump saved global routing demand without invoking the router or saving the DB.
# Set ODB_PATH to the post-GRT timing repair database, GRID_PATH to a new TSV.
read_db $::env(ODB_PATH)
set g [[ord::get_db_block] getGCellGrid]
set xs [$g getGridX]
set ys [$g getGridY]
set out [open $::env(GRID_PATH) {WRONLY CREAT EXCL}]
puts $out "layer\tx_dbu\ty_dbu\tcapacity\tusage"
foreach name {Metal2 Metal3 Metal4} {
    set layer [[ord::get_db_tech] findLayer $name]
    set i 0
    foreach x $xs {
        set j 0
        foreach y $ys {
            puts $out [join [list $name $x $y [$g getCapacity $layer $i $j] [$g getUsage $layer $i $j]] "\t"]
            incr j
        }
        incr i
    }
}
close $out
