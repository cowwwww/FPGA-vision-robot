# Read-only visual-motion diagnostics. No motor/key/source writes.
load_package insystem_source_probe
load_package jtag
proc value_of {bits} {
 set v 0;foreach b [split $bits ""] {set v [expr {($v<<1)|$b}]};return $v
}
proc signed_field {v width} {
 set sign [expr {1<<($width-1)}]
 return [expr {$v&$sign ? $v-(1<<$width):$v}]
}
set found 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  array unset ids
  foreach inst [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev] {
   set ids([lindex $inst 3]) [lindex $inst 0]
  }
  if {![info exists ids(ODOM)] || ![info exists ids(OSTA)]} {continue}
  start_insystem_source_probe -hardware_name $hw -device_name $dev
  set stable 0
  for {set i 0} {$i<100} {incr i} {
   set a [read_probe_data -instance_index $ids(ODOM)]
   set s [read_probe_data -instance_index $ids(OSTA)]
   set b [read_probe_data -instance_index $ids(ODOM)]
   if {$a eq $b} {set stable 1;break}
  }
  end_insystem_source_probe
  if {!$stable} {error "No coherent odometry sample"}
  set v [value_of $b];set q [value_of $s]
  puts "VISUAL_ODOMETRY coherent=1 units=pixels"
  foreach {name shift width} {total_x 140 32 total_y 108 32 dx 102 6 dy 96 6} {
   puts "$name=[signed_field [expr {($v>>$shift)&((1<<$width)-1)}] $width]"
  }
  foreach {name shift mask} {reference_id 80 65535 current_id 64 65535 best_sad 48 65535 second_sad 32 65535 contrast 24 255 dropped_frames 8 65535 accepted_now 6 1 rejected_now 5 1 tracking_valid 4 1 continuity_lost 3 1 overflow 2 1 boundary 1 1 match_valid 0 1} {
   puts "$name=[expr {($v>>$shift)&$mask}]"
  }
  set accepted [expr {($q>>64)&0xffffffff}];set rejected [expr {($q>>32)&0xffffffff}]
  puts "accepted_results=$accepted rejected_results=$rejected absolute_y_pixels=[expr {$q&0xffffffff}]"
  if {$accepted+$rejected>0} {puts "acceptance_percent=[expr {100.0*$accepted/($accepted+$rejected)}]"}
  set found 1
 }
}
if {!$found} {error "ODOM/OSTA missing; V37 diagnostic firmware required"}
