"""Decode a fixed, mocked JTAG capture; no cable or physical board is touched."""
from pathlib import Path
import tkinter
root=Path(__file__).resolve().parents[2]
tcl=tkinter.Tcl()
sw=0b1100000000;keys=0b1011;leds=0b1010010101
board=(31<<24)|(sw<<14)|(keys<<10)|leds
segments=[120,71,36,121,64,127] # HEX0=7, HEX1=L, HEX2=2, HEX3=1, HEX4=0, HEX5=blank
hexword=sum(s<<(7*i) for i,s in enumerate(segments))
tcl.eval('''
proc load_package {args} {}
proc get_hardware_names {} {return {MOCK}}
proc get_device_names {args} {return {5CSE_MOCK}}
proc get_insystem_source_probe_instance_info {args} {return {{0 0 0 BRD0} {1 0 0 HEXS}}}
proc start_insystem_source_probe {args} {}
proc end_insystem_source_probe {args} {}
set captured {}
rename puts original_puts
proc puts {s} {lappend ::captured $s}
''')
tcl.eval('proc read_probe_data {args} {if {[lindex $args 1]==0} {return '+format(board,'032b')+'} {return '+format(hexword,'042b')+'}}')
tcl.eval((root/'board/tools/read_board_io.tcl').read_text())
lines=set(tcl.splitlist(tcl.eval('set captured')))
expected={'firmware_version=31','SW9=1','SW8=1','SW0=0','KEY2_pressed=1','KEY0_pressed=0',
          'HEX0=7 raw_segments=0x78','HEX1=L raw_segments=0x47','HEX2=2 raw_segments=0x24',
          'HEX3=1 raw_segments=0x79','HEX4=0 raw_segments=0x40','HEX5=_ raw_segments=0x7F'}
assert expected<=lines,expected-lines
assert all(f'LEDR{i}={(leds>>i)&1}' in lines for i in range(10))
print('PASS V31 mocked JTAG firmware/SW/active-low KEY/LEDR/actual HEX segment decoding; no physical reads')
