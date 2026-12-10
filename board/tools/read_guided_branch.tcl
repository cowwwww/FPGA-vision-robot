# V33 read-only selected-arm geometry/control diagnostic. Not invoked automatically.
load_package insystem_source_probe
load_package jtag
proc value_of {bits} {
 set value 0
 foreach bit [split $bits ""] {set value [expr {($value<<1)|$bit}]}
 return $value
}
set found 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  foreach inst [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev] {
   set id [lindex $inst 3]
   if {$id ne "GARM" && $id ne "GDRV"} {continue}
   set idx [lindex $inst 0]
   start_insystem_source_probe -hardware_name $hw -device_name $dev
   set stable 0
   for {set n 0} {$n<20} {incr n} {
    set a [read_probe_data -instance_index $idx]
    set b [read_probe_data -instance_index $idx]
    if {$a eq $b} {set stable 1;break}
   }
   end_insystem_source_probe
   if {!$stable} {puts "$id unstable; retry";continue}
   set v [value_of $b]
   puts "$id=$b stable_pair=1"
   if {$id eq "GARM"} {
    puts "frame=[expr {$v&65535}] epoch=[expr {($v>>16)&255}] validLR=[expr {($v>>24)&3}] same_frame_uniqueLR=[expr {($v>>26)&3}] alignedLR=[expr {($v>>28)&3}] seeded=[expr {($v>>30)&1}] freshfork=[expr {($v>>31)&1}]"
    puts "left_far=[expr {($v>>32)&511}],[expr {($v>>41)&255}] left_near=[expr {($v>>49)&511}],[expr {($v>>58)&255}]"
    puts "right_far=[expr {($v>>66)&511}],[expr {($v>>75)&255}] right_near=[expr {($v>>83)&511}],[expr {($v>>92)&255}] stem_x=[expr {($v>>100)&511}] merge_y=[expr {($v>>109)&255}]"
   } else {
    puts "failure=[expr {($v>>29)&7}] phase=[expr {($v>>27)&3}] proven=[expr {($v>>26)&1}] epoch=[expr {($v>>18)&255}] steering_right=[expr {($v>>17)&1}] arc_bucket=[expr {($v>>14)&7}] age_ms=[expr {($v>>2)&4095}] pivot_right=[expr {($v>>1)&1}] active=[expr {$v&1}]"
   }
   set found 1
  }
 }
}
if {!$found} {error "V33 GARM/GDRV probes missing"}
