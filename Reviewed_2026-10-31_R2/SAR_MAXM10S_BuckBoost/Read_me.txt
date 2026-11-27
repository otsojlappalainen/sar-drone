SAR_MAXM10S_BuckBoost - REVIEWED R2 SCHEMATIC / UNROUTED P2 PLACEMENT
31 October 2026 | KiCad 10.0.7

Open SAR_MAXM10S_BuckBoost.kicad_pro. Schematic.pdf has all sheets; preview/ has PNGs.
Libraries and footprints are local to this project. Earlier R1 projects are
preserved in ../../Redesign_2026-10-31. These R2 copies supersede those drafts
for the corrections in ../Change_log.txt. Do not order this PCB yet.

Configured ERC: 0 violations. Enabling all ignored rule categories adds
7 warnings: {'four_way_junction': 2, 'footprint_filter': 5}.
Those warnings are drawing junction style and stock footprint filter names;
physical pad numbers are checked separately. ERC does not prove the circuit.
All pins connected or explicit NC; intended nets match the exported netlist.
Manufacturer physical-function pin checks: 109.
Fresh native PCB reload: all numbered pad nets match the schematic.

The board has no tracks, vias or copper zones. There are
153 unrouted connections. Placement DRC still reports:
{'hole_clearance': 4, 'copper_edge_clearance': 2, 'drill_out_of_range': 12, 'text_height': 57, 'silk_overlap': 13, 'silk_over_copper': 5}
No shorts, copper clearance, mask bridge or courtyard overlap violations were
reported for this placement. Other errors/warnings and all routing remain.
See placement_drc.json. Custom USB hole/edge clearance and 0.2mm thermal-hole
drills versus the provisional 0.3mm rule require manufacturing review.

Read ../Deep_review.txt for confirmed fixes, assumptions and open validation.
../Bench_test_plan.csv lists the measurements needed after a routed build.
../Independent_circuit_rules.csv records desk checks on exported nets.
../Calculations.csv records bounded calculations, not simulated hardware.
Purchase_list.csv uses cached stock evidence; recheck before purchasing.
No whole-board simulation or physical test has been passed.

Power: protected 1S LiPo -> BQ24074 power path -> TPS63802 buck-boost.
Output nominal 3.3108V. JP1 shunt enables 3.3V. JP2 OPEN/DNP disables charging
until an actual battery and temperature window are qualified. R13=8.66k,
approximately 103mA nominal charge (not a guaranteed exact 100mA).
J2: 1 protected BAT+, 2 GND, 3 NTC; not a standard 2-pin battery harness.
EN1=GPIO4, EN2=GPIO15: 00 USB100, 10 USB500, 11 standby, 01 adapter ILIM.
Do not select adapter ILIM on an ordinary USB port. Enumeration/current
authorization and suspend sequencing need firmware. Initial 100mA USB mode
does not guarantee battery-free boot. This remains an open system issue.
Self-powered USB-OTG requires a suitable VBUS sensing circuit to be added;
native Serial/JTAG programming/boot behavior must also be tested.
R2 USB data ESD part has no VBUS pin; there is currently no dedicated VBUS TVS.
MAX17048 estimates battery state; it does not provide cell protection.
