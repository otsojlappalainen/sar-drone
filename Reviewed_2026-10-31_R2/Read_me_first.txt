REVIEWED R2 DRAFTS - 31 OCTOBER 2026

Start with Deep_review.txt. Open one of the three project folders and its
matching .kicad_pro file. Schematic.pdf is the current full drawing.
Native PCBs are UNROUTED placement studies and are not ready to fabricate.

The custom MAX and SAM drafts include corrected USB protection and charger
labels, an adjusted ISET resistor, and a larger BAT bypass capacitor.
All three include GNSS startup/interference verification notes.

Configured ERC:0 on all three. Additional component rules:127 PASS_DESK.
Unsuppressed drawing/library warnings and substantial PCB DRC work remain.
USB-only boot, USB VBUS detection, battery qualification, voltage transients
and RF coexistence are not validated. See the report and bench test plan.

R1 projects and earlier designs are unchanged. Their hash evidence is here.
Audit_evidence/simulation includes the conditional USB DC model and results,
plus the failed converter-simulation log; no whole-board simulation passed.
Shopping_list_Finland_R2.csv uses cached evidence, not reserved inventory.
No ordering or desktop interaction was performed.
