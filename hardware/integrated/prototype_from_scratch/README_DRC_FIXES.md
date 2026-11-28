# Thesis PCB footprint corrections — 8 November 2026

Open `prototype_from_scratch.kicad_pro` from this extracted project directory.
Keep the supplied `.pretty` directories and library tables beside the project.

## Changes

- U3 was already at X196.600, Y190.000, 90 degrees in the supplied ZIP; no further movement was needed.
- U1: changed all twelve plated ground/thermal-pad drills from 0.20 mm to 0.30 mm. Copper pad diameter remains 0.60 mm, providing a 0.15 mm nominal annular ring. Saved this variant in `Thesis_Local.pretty` and updated the schematic footprint field to match.
- U13: reduced the sixteen pad solder-mask expansions from 0.102 mm to 0.050 mm, and adjusted the separate A1 mask polygon to the same nominal expansion. The nominal mask web to the centre ground pad is now 0.100 mm. Updated both the board instance and the supplied footprint library. Copper lands and paste apertures were preserved.
- Mounting holes: assigned H1 through H4 and marked them as board-only, excluded from BOM and position files. All hole positions were preserved, including H2 at X216.000, Y86.500.
- Packaged and registered the existing Thesis_Power switch footprint inside the project directory so it resolves using a relative path.
- Preserved all electrical connections, component positions, rotations, board outline, clearance rules, and rule severities.

## Verification

Native KiCad 10.0.8 DRC and ERC were run on the corrected files.
The supplied DRC.rpt and ERC.rpt are the new reports.

- Board outline: no invalid-outline errors.
- Component courtyards: no overlap errors.
- U1 drill-size errors: cleared.
- U13 solder-mask bridge errors: cleared.
- Mounting-hole duplicate-reference and schematic-parity warnings: cleared.
- PCB/schematic parity issues: zero.
- Remaining non-connectivity DRC errors: zero after the JLCPCB-specific J1 update below.
- Remaining DRC warnings: 59 silkscreen warnings and three existing footprint/library differences. Silkscreen cleanup remains for the routing/layout phase.
- Unconnected items: 293, expected because routing has not started.
- ERC: zero errors, four warnings (two intentional TPS63060 library differences and two existing local/global-label-name warnings).

## JLCPCB-specific update

Intended baseline: two-layer FR-4, 1.6 mm board, 1 oz outer copper, green solder mask. This is a design target, not a placed order or final fabrication approval.

JLCPCB's published rigid-PCB NPTH-to-track clearance is 0.20 mm. The original USB4105 stock footprint's 0.1944 mm clearance is slightly below that limit.

- Saved a project-local `Thesis_Local:USB_C_GCT_USB4105_JLC_RoundedGND` variant.
- Changed the corner-radius ratio of coincident ground pads A1/B12 and A12/B1 from 0.25 to 0.40. Pad centres and outer dimensions remain 0.60 x 1.15 mm; connector holes, hole sizes, shell stakes, PCB-edge alignment and all electrical connections are preserved. Only the four pads' rounded corners are changed. This is an adapted land pattern, not an unchanged copy of GCT's recommended pattern.
- The analytical nominal copper-to-NPTH gap is approximately 0.216 mm, above the 0.20 mm JLCPCB limit. Native KiCad DRC clears all four hole-clearance checks with the rule below.
- Added `prototype_from_scratch.kicad_dru` with a 0.20 mm hole-clearance rule applying only when both objects belong to J1. The board's existing 0.25 mm hole clearance remains in force elsewhere. No errors were excluded or downgraded.
- Set the board's absolute minimum copper clearance to 0.15 mm. Default net-class clearance remains 0.20 mm, minimum track width remains 0.20 mm, and copper-to-board-edge clearance remains 0.50 mm.
- Added track-width presets: 0.20, 0.25, 0.50, 0.80, 1.00, 1.50 and 2.00 mm. Added a via preset with diameter 0.60 mm and drill 0.30 mm. Preset widths are choices for routing; they do not establish a current rating for each net.
- Updated the J1 footprint assignment in the schematic to match the board.

Final native KiCad 10.0.8 results are in DRC.json and ERC.json, with readable text versions in DRC.rpt and ERC.rpt. DRC has 62 warnings, zero other violations and 293 expected unrouted connections. PCB/schematic parity has zero issues. ERC has zero errors and the four existing warnings listed above.

This remains an unrouted design checkpoint. Routing, ground returns, thermal connections and final manufacturing review still need completion.

JLCPCB capability reference (rigid PCB):
https://jlcpcb.com/capabilities/pcb-capabilities

GCT USB4105 product/drawing reference:
https://gct.co/connector/usb4105

## Reference used for U13 mask correction

STMicroelectronics, VL53L5 product family PCB design guidelines and handling, version 5.0, PCB Layout guidelines: mask opening length and width equal PCB land length and width plus 0.1 mm (0.05 mm expansion per side).
https://www.st.com/resource/en/board_manufacturing_specification/pcb-manufacturing-guidelines-vl53l5.pdf
