SAR XIAO Carrier Wired — drawing B2

This is the carrier schematic rearranged to show continuous signal wiring.
Open SAR_XIAO_Carrier_Wired.kicad_pro in KiCad 10, or view the matching PDF.

XIAO is on the upper left, GNSS UART above/right, microSD on the upper right,
BMI270 and BME280 below the shared I2C rails, and battery wiring at lower right.
Power and ground use conventional global symbols to avoid long supply wires.
Wire crossings join only where a junction dot is shown.

Graphical symbol pin positions were reordered for readable connections.
Physical pin numbers, component values and footprint assignments are unchanged.
The 13 functional electrical nets were compared to the previous B1 carrier
schematic and match exactly. ERC reports zero errors and zero warnings.
C3-C6 show a compact 100nF field; their full 100nF/16V/X7R values remain in
the Value fields and BOM. These capacitors bypass VDD and VDDIO separately.

This is a schematic drawing update. No PCB layout was created for this copy.
The earlier exploratory .kicad_pcb remains in the original SAR_XIAO_Carrier
folder; it is an unfinished placement draft and is not fabrication-ready.
The original projects are preserved. LoRa is omitted.

Architecture is unchanged: complete XIAO module, bare BMI270/BME280, direct
microSD socket, and an external SparkFun GPS-18037 MAX-M10S UART breakout.
J2 order is custom: 1=3V3, 2=GND, 3=GNSS RX, 4=GNSS TX. Wire by signal labels,
not the physical order of SparkFun header pads. J4 needs wires to the actual
XIAO underside BAT+/BAT- contacts. It does not reach them through the 14 edge
headers. Battery pack/capacity remain TBD. Peak power and low-battery regulation
still need hardware measurements before committing to a manufactured board.

Libraries and footprints are bundled locally. Keep those directories and the
library tables next to the KiCad project. For original component references
and detailed design assumptions, see ../SAR_XIAO_Carrier/Design_notes.txt.
