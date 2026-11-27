SAR_XIAO_SAMM10Q_Hybrid - REVIEWED R2 SCHEMATIC / UNROUTED P2 PLACEMENT
31 October 2026 | KiCad 10.0.7

Open SAR_XIAO_SAMM10Q_Hybrid.kicad_pro. Schematic.pdf has all sheets; preview/ has PNGs.
Libraries and footprints are local to this project. Earlier R1 projects are
preserved in ../../Redesign_2026-10-31. These R2 copies supersede those drafts
for the corrections in ../Change_log.txt. Do not order this PCB yet.

Configured ERC: 0 violations. Enabling all ignored rule categories adds
2 warnings: {'footprint_filter': 2}.
Those warnings are drawing junction style and stock footprint filter names;
physical pad numbers are checked separately. ERC does not prove the circuit.
All pins connected or explicit NC; intended nets match the exported netlist.
Manufacturer physical-function pin checks: 45.
Fresh native PCB reload: all numbered pad nets match the schematic.

The board has no tracks, vias or copper zones. There are
47 unrouted connections. Placement DRC still reports:
{'text_height': 17, 'silk_overlap': 2, 'silk_over_copper': 15}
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

XIAO includes USB, ESP32, Wi-Fi antenna, charging and its own 3.3V converter.
J2: pin1 protected BAT+, pin2 GND. J5 wires to the actual underside XIAO
BAT+/BAT- pads; these are not its fourteen main header contacts. Verify the
actual board revision, shared 3.3V current budget and charging current.
Do not count the 600mA schematic annotation as spare peripheral current.
The buck supply may lose 3.3V regulation at a low 1S battery voltage.
XIAO charging operates with USB connected; pack compatibility is unresolved.
