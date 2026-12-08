# Out-of-context Vivado run of the OMD-C core (omdc_system, or any module of
# hw/rtl/) at 322.266 MHz: synthesis, optionally placement and routing, and
# the timing / utilization reports. No IP and no board needed: this is the
# first thing to run once Vivado is available, to replace the Yosys estimates
# of hw/syn/estimate.sh.
#
#   vivado -mode batch -source hw/syn/vivado_ooc.tcl -tclargs [options]
#     -top <module>        default omdc_system; omdc_card_core = the core with
#                          its receive clock crossings (three clocks)
#     -part <part>         default xcu55c-fsvh2892-2L-e (Alveo U55C); e.g.
#                          xcvu2p-fsvj2104-3-e for an ultra-low-latency card
#     -impl                also place and route (default: synthesis only)
#     -G NAME=VALUE        a top-level parameter (repeatable)
#     -out <dir>           default build-vivado/<top>
#     -xdc <file>          default hw/syn/omdc_card_ooc.xdc for omdc_card_core,
#                          hw/syn/omdc_ooc.xdc (one clock) otherwise
#
# Results in <out>: timing_synth.rpt, util_synth.rpt (and *_impl.rpt with
# -impl), the 20 worst paths, and a checkpoint per stage.

set top omdc_system
set part xcu55c-fsvh2892-2L-e
set impl 0
set generics {}
set out ""
set xdc ""
for {set i 0} {$i < [llength $argv]} {incr i} {
  set a [lindex $argv $i]
  switch -- $a {
    -top   { incr i; set top [lindex $argv $i] }
    -part  { incr i; set part [lindex $argv $i] }
    -impl  { set impl 1 }
    -G     { incr i; lappend generics [lindex $argv $i] }
    -out   { incr i; set out [lindex $argv $i] }
    -xdc   { incr i; set xdc [file normalize [lindex $argv $i]] }
    default { puts "unknown argument $a"; exit 2 }
  }
}
set root [file normalize [file join [file dirname [info script]] ../..]]
if {$out eq ""} { set out [file join $root build-vivado $top] }
file mkdir $out

# All RTL; the package first. Unused modules are dropped by synthesis.
set rtl [file join $root hw rtl]
read_verilog -sv [file join $rtl omdc_pkg.sv]
foreach f [lsort [glob [file join $rtl *.sv]]] {
  if {[file tail $f] ne "omdc_pkg.sv"} { read_verilog -sv $f }
}
if {$xdc eq ""} {
  set xdc [file join $root hw syn [expr {$top eq "omdc_card_core" ? "omdc_card_ooc.xdc" : "omdc_ooc.xdc"}]]
}
read_xdc -mode out_of_context $xdc

set gargs {}
foreach g $generics { lappend gargs -generic $g }
synth_design -top $top -part $part -mode out_of_context -include_dirs $rtl {*}$gargs \
  -flatten_hierarchy rebuilt -retiming
write_checkpoint -force [file join $out synth.dcp]
report_timing_summary -max_paths 20 -file [file join $out timing_synth.rpt]
report_utilization -hierarchical -file [file join $out util_synth.rpt]
report_ram_utilization -file [file join $out ram_synth.rpt]
report_cdc -details -file [file join $out cdc_synth.rpt]

if {$impl} {
  opt_design
  place_design
  phys_opt_design
  route_design
  write_checkpoint -force [file join $out route.dcp]
  report_timing_summary -max_paths 20 -file [file join $out timing_impl.rpt]
  report_utilization -hierarchical -file [file join $out util_impl.rpt]
  report_design_analysis -logic_level_distribution -file [file join $out levels_impl.rpt]
}

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
puts "omdc: $top on $part: worst setup slack $wns ns ([expr {$impl ? "routed" : "synthesized"}]); reports in $out"
