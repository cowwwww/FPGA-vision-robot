# Read-only odometry acquisition. The sole source write requests a camera frame.
# Optional argument: expected firmware ID (default43). No motor/key writes.
load_package insystem_source_probe
load_package jtag
set expected 43
if {[llength $argv]>0} {set expected [lindex $argv 0]}
proc word {idx} {
 for {set n 0} {$n<8} {incr n} {
  set a [read_probe_data -instance_index $idx]
  set b [read_probe_data -instance_index $idx]
  if {$a eq $b} {
   set v 0;foreach bit [split $b ""] {set v [expr {($v<<1)|$bit}]};return $v
  }
 }
 return -1
}
proc signed {v width} {
 return [expr {$v&(1<<($width-1)) ? $v-(1<<$width):$v}]
}
set found 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  array unset ids
  foreach inst [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev] {
   set ids([lindex $inst 3]) [lindex $inst 0]
  }
  set ready 1
  foreach id {ODOM OSTA BRD0 HEXS} {if {![info exists ids($id)]} {set ready 0}}
  if {!$ready} {continue}
  start_insystem_source_probe -hardware_name $hw -device_name $dev
  set io [word $ids(BRD0)]
  if {$io<0 || (($io>>24)&255)!=$expected} {error "Expected firmware$expected"}
  set start [clock milliseconds];set run_since -1;set stopped_since -1;set captured 0
  puts "ODOMETRY_READY firmware=$expected";flush stdout
  while {[clock milliseconds]-$start<180000} {
   set a [word $ids(ODOM)];set q [word $ids(OSTA)];set v [word $ids(ODOM)]
   set io [word $ids(BRD0)];set hex [word $ids(HEXS)]
   set elapsed [expr {[clock milliseconds]-$start}]
   if {$io<0} {after 5;continue}
   set running [expr {($io>>5)&1}]
   if {$a>=0 && $a==$v && $q>=0} {
    set line "t_ms=$elapsed running=$running BRD0=$io HEXS=$hex"
    foreach {name shift width} {total_x 140 32 total_y 108 32 dx 102 6 dy 96 6} {
     append line " $name=[signed [expr {($v>>$shift)&((1<<$width)-1)}] $width]"
    }
    foreach {name shift mask} {reference_id 80 65535 current_id 64 65535 best_sad 48 65535 second_sad 32 65535 contrast 24 255 dropped 8 65535 tracking 4 1 continuity_lost 3 1 boundary 1 1 match_valid 0 1} {
     append line " $name=[expr {($v>>$shift)&$mask}]"
    }
    append line " accepted=[expr {($q>>64)&0xffffffff}] rejected=[expr {($q>>32)&0xffffffff}] absolute_y=[expr {$q&0xffffffff}]"
    puts $line;flush stdout
   }
   if {$running} {
    if {$run_since<0} {set run_since $elapsed;puts "RUN_START t_ms=$elapsed";flush stdout}
    set stopped_since -1
    if {!$captured && $elapsed-$run_since>=500 && [info exists ids(GCTL)]} {
     set req [string index [read_source_data -instance_index $ids(GCTL)] end]
     set new [expr {$req eq "1" ? 0:1}]
     write_source_data -instance_index $ids(GCTL) -value $new
     puts "FRAME_CAPTURE_REQUEST t_ms=$elapsed";flush stdout;set captured 1
    }
   } elseif {$run_since>=0} {
    if {$stopped_since<0} {set stopped_since $elapsed}
    if {$elapsed-$stopped_since>=300} {puts "RUN_END t_ms=$elapsed";flush stdout;break}
   }
   after 5
  }
  end_insystem_source_probe;set found 1
 }
}
if {!$found} {error "ODOM/OSTA/BRD0/HEXS probes missing"}
