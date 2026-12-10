# V32 read-only, EOF-latched real-board junction evidence.
load_package insystem_source_probe
load_package jtag
set found 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  foreach inst [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev] {
   if {[lindex $inst 3] ne "JUNC"} {continue}
   set idx [lindex $inst 0]
   start_insystem_source_probe -hardware_name $hw -device_name $dev
   set stable 0
   for {set n 0} {$n<20} {incr n} {
    set a [read_probe_data -instance_index $idx]
    set b [read_probe_data -instance_index $idx]
    if {$a eq $b} {set stable 1;break}
   }
   end_insystem_source_probe
   if {!$stable} {error "No stable JUNC sample; retry"}
   set value 0;foreach bit [split $b ""] {set value [expr {($value<<1)|$bit}]}
   puts [format "JUNC=0x%08X stable_pair=1" $value]
   puts "frame_sequence_mod64=[expr {($value>>26)&63}]"
   puts "transverse_near=[expr {($value>>25)&1}]"
   puts "published_near=[expr {($value>>24)&1}]"
   set mask [expr {$value&0xffffff}]
   puts [format "fork_mask=0x%06X" $mask]
   puts "fork_near_band=[expr {($mask>>20)&15}]"
   for {set bit 0} {$bit<24} {incr bit} {
    if {($mask>>$bit)&1} {puts "connected_fork_merge_y=[expr {24+8*$bit}]"}
   }
   set found 1
  }
 }
}
if {!$found} {error "JUNC probe missing: V32 is required"}
