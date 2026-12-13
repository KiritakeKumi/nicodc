# SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
# Copyright (c) 2026 Kiritake Kumi

# read_ndcs.tcl
# Read live MS1768 full-shell telemetry from ISSP instance "NDCS"
if {[info exists env(JTAG_CABLE)] && $env(JTAG_CABLE) ne ""} {
    set cable $env(JTAG_CABLE)
} else {
    set hw_list [get_hardware_names]
    if {[llength $hw_list] == 0} {
        error "No JTAG hardware found. Connect a JTAG cable or set JTAG_CABLE."
    }
    set cable [lindex $hw_list 0]
}
puts "Using JTAG cable: $cable"
set insts [get_insystem_source_probe_instance_info -hardware_name $cable -device_name "@1*"]
puts "ISSP instances: $insts"
set idx -1
foreach inst $insts {
    if {[lindex $inst 3] eq "NDCS"} { set idx [lindex $inst 0] }
}
if {$idx < 0} { error "ISSP instance 'NDCS' not found!" }

start_insystem_source_probe -hardware_name $cable -device_name "@1*"
proc hex_slice {hexstr lo hi} {
    set hexstr [string toupper $hexstr]
    set total_bits [expr {[string length $hexstr] * 4}]
    set val 0
    for {set b $hi} {$b >= $lo} {incr b -1} {
        set nib_idx [expr {($total_bits - 1 - $b) / 4}]
        set bit_in_nib [expr {$b % 4}]
        scan [string index $hexstr $nib_idx] "%x" nib
        set val [expr {($val << 1) | (($nib >> $bit_in_nib) & 1)}]
    }
    return $val
}
set p [read_probe_data -instance_index $idx -value_in_hex]
puts "RAW=$p"
puts [format "MAGIC=0x%08X ('NDCS') uptime=%ds tx_clk=%d Hz tx_frames=%d" \
    [hex_slice $p 0 31] [hex_slice $p 32 63] [hex_slice $p 64 95] [hex_slice $p 96 127]]
puts [format "Clocks/PHY: iopll=%d fpll=%d tx_ready=0x%X ddr4_cal_ok=%d ddr4_cal_fail=%d" \
    [hex_slice $p 133 133] [hex_slice $p 132 132] [hex_slice $p 128 131] \
    [hex_slice $p 134 134] [hex_slice $p 135 135]]
puts [format "PCIe#1:     perstn=%d dlup=%d ltssm=0x%02X lane_act=0x%X speed=Gen%d coreclk=%d kHz" \
    [hex_slice $p 167 167] [hex_slice $p 136 136] [hex_slice $p 137 141] \
    [hex_slice $p 142 145] [hex_slice $p 146 147] [hex_slice $p 200 219]]
puts [format "PCIe Recal: st=%d cal_done=0x%02X runs=%d busy=%d tout=%d npor=%d app_nr=%d need=%d" \
    [hex_slice $p 220 223] [hex_slice $p 224 229] [hex_slice $p 230 233] \
    [hex_slice $p 234 234] [hex_slice $p 235 235] [hex_slice $p 236 236] \
    [hex_slice $p 237 237] [hex_slice $p 238 238]]
puts [format "QSFP-HDMI:  modprsl=%d hpd=%d ds250=%d nb7=%d scl=%d sda=%d init_st=%d init_errs=%d" \
    [hex_slice $p 148 148] [hex_slice $p 149 149] [hex_slice $p 150 150] [hex_slice $p 151 151] \
    [hex_slice $p 153 153] [hex_slice $p 152 152] [hex_slice $p 154 157] [hex_slice $p 158 165]]
puts [format "DC Core:    crtc_en=%d underrun_cnt=%d" \
    [hex_slice $p 166 166] [hex_slice $p 168 199]]
end_insystem_source_probe
