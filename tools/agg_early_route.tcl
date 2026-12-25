# Identical short routes of the repaired, pre-CTS placement. For ranking
# only. This does not replace the full 50-iteration production route.
read_db $::env(ODB_PATH)
set block [ord::get_db_block]
if {[$block getDbUnitsPerMicron] != 1000 || [[$block getDieArea] xMax] != 1724160 ||
    [[$block getDieArea] yMax] != 710640} {error "unexpected floorplan"}
set_routing_layers -signal Metal2-Metal4 -clock Metal2-Metal4
set_macro_extension 0
set_global_routing_layer_adjustment * 0.12
global_route -congestion_iterations 3 -verbose -allow_congestion
