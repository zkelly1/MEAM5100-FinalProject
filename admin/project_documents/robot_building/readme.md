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
