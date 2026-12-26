# Automated Xilinx Vivado project creation script
# Target: Digilent Nexys A7-100T (xc7a100tcsg324-1)
# Usage:  vivado -mode batch -source scripts/create_vivado_project.tcl

set proj_name "fpga_drone_sequencer"
set proj_dir  "./vivado_proj"
set part_name "xc7a100tcsg324-1"

create_project $proj_name $proj_dir -part $part_name -force

add_files -fileset sources_1 [glob ./src/*.vhd]
add_files -fileset constrs_1 ./constraints/Nexys-A7-100T.xdc
add_files -fileset sim_1     ./sim/tb_drone_sequencer.vhd

set_property top top_drone_sequencer [current_fileset]
set_property top tb_drone_sequencer  [get_filesets sim_1]
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "Project $proj_name created successfully for $part_name."
