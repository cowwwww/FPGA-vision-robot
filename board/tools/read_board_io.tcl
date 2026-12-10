# V31 read-only physical board I/O, sampled from the signals driving the pins.
# Run: quartus_stp -t board/tools/read_board_io.tcl
load_package insystem_source_probe
load_package jtag
proc stable_word {idx} {
 for {set n 0} {$n<20} {incr n} {
  set a [read_probe_data -instance_index $idx]
  after 10
  set b [read_probe_data -instance_index $idx]
  if {$a eq $b} {
   set value 0
   foreach bit [split $b ""] {set value [expr {($value << 1) | $bit}]}
   return $value
  }
 }
 error "Probe changed during every pair; retry for a stable reading"
}
proc glyph {v} {
 # Active-low DE1-SoC segments, including mission L/r and blank.
 set table [dict create 64 0 121 1 36 2 48 3 25 4 18 5 2 6 120 7 0 8 16 9 8 A 3 b 70 C 33 d 6 E 14 F 71 L 47 r 127 _]
 if {[dict exists $table $v]} {return [dict get $table $v]}
 return [format "segments:0x%02X" $v]
}
set seen_board 0
set seen_hex 0
foreach hw [get_hardware_names] {
 foreach dev [get_device_names -hardware_name $hw] {
  if {![string match "*5CSE*" $dev]} {continue}
  set insts [get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev]
  start_insystem_source_probe -hardware_name $hw -device_name $dev
  foreach inst $insts {
   set id [lindex $inst 3]
   if {$id ne "BRD0" && $id ne "HEXS"} {continue}
   set value [stable_word [lindex $inst 0]]
   puts [format "%s=0x%X stable_pair=1" $id $value]
   if {$id eq "BRD0"} {
    puts "firmware_version=[expr {($value>>24)&255}]"
    for {set i 0} {$i<10} {incr i} {puts "SW$i=[expr {($value>>(14+$i))&1}]"}
    for {set i 0} {$i<4} {incr i} {puts "KEY${i}_pressed=[expr {1-(($value>>(10+$i))&1)}]"}
    for {set i 0} {$i<10} {incr i} {puts "LEDR$i=[expr {($value>>$i)&1}]"}
    set seen_board 1
   } else {
    for {set i 0} {$i<6} {incr i} {
     set seg [expr {($value>>(7*$i))&127}]
     puts [format "HEX%d=%s raw_segments=0x%02X" $i [glyph $seg] $seg]
    }
    set seen_hex 1
   }
  }
  end_insystem_source_probe
 }
}
if {!$seen_board || !$seen_hex} {error "BRD0/HEXS missing: direct I/O probes require V31 or later; no inferred HEX values emitted"}
