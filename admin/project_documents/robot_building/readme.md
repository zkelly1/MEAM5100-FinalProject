# Robot build source files

Downloaded from Team12's Google Drive on November 30, 2026. Original file bytes
are preserved; no files in Drive were moved or modified. `sources.json` records
Drive identifiers, timestamps, sizes and SHA-256 checksums.

- `WholeCar1129.zip`: newest assembly archive found in Final_Team12/CAD.
  Contains `WholeCar1129.SLDASM` and its part/subassembly files (27 entries).
  Keep the archive intact and extract it to a separate directory when opening in
  SolidWorks. Only the motor, bracket and wheel have STEP files; there is no
  neutral-format export of the full assembly inside that ZIP.
- `WholeCar1129.STEP`: full-assembly STEP AP214 export added to Drive November 30,
  2026 at 3:27 PM Eastern. Exported by SolidWorks 2026; contains 28 product
  definitions, 37 assembly occurrences, 62 solid BREP records, millimeter units
  and color records. Download size and STEP end marker verified. Open CASCADE conversion
  preserves 36 leaf component instances in the Webots model.
- `MEAM5100_Team12_Design_Plan_1.docx`: November 5 design plan, chassis layout,
  parts, proposed dimensions and drivetrain calculations.
- `MEAM5100_Team12_Lab4.2_Circuits_1.docx`: November 20 electrical build document,
  BOM, wiring walkthrough, circuit drawings and sensor placement.

The CAD-derived Webots representation is in `../../../code/sim/robot/`.
Use the current firmware in `../../../code/src/robot/` as the source of truth
for software behavior, sensor channels, pin assignments and control constants.
No assembly dimensions have been inferred from opaque SolidWorks binary data.
Older CAD archives and duplicate draft presentations were omitted.

- `WholeCar1201.STEP`: December 1 complete AP214 assembly from Team 12's CAD folder.
  This is the current Webots geometry source (38 component instances). The
  supplemental small servo, side arm and standoffs are retained separately.

December 2 check: the Drive CAD folder still lists WholeCar1201.STEP as its
newest full-assembly STEP. Its MD5 matches the local file. WholeCar1201.zip
has now also been downloaded, its size and archive CRC verified, and its
SHA-256 recorded in sources.json. It contains WholeCar1201.SLDASM and the
SolidWorks parts; it is preserved intact. STEP provides static geometry,
not a verified servo command-to-angle calibration or mechanical travel limit.

A later December 2 refresh found WholeCar1202.STEP and WholeCar1202.zip,
uploaded at 2:08 PM Eastern. Both are downloaded and verified; source hashes
are recorded in sources.json. WholeCar1202.STEP is now the Webots source:
39 instances including the T-shaped Part4 whisker, with the scoop exported
in its tucked pose. December 1 files remain archived unchanged.
