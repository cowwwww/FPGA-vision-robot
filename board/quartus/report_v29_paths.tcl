project_open robot_board
create_timing_netlist
read_sdc
update_timing_netlist
report_timing -setup -npaths 8 -detail full_path -file ../../validation_v29/timing_paths_r1.rpt
delete_timing_netlist
project_close
