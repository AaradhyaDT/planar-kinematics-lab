---
name: freecad
description: Build and inspect FreeCAD parametric solids, use its Python or MCP tools, and export STEP or validated STL for an external FFF slicer.
---

# FreeCAD

- Use Sketcher constraints and Part Design features for dimensioned, editable mechanical parts. Preserve the FCStd master. An imported STEP can retain solid geometry without the original feature history.
- Discover the FreeCAD MCP tools and check the intended document before editing. The GUI bridge requires the addon and an active connection. Headless execution runs in a separate process and requires a configured freecadcmd. Explicitly open and save files in that process. If neither runtime is available, name the fallback CAD engine and report its output separately.
- Before export, confirm millimeters, overall size, intended body count, and valid closed solids. Use Part Check Geometry or inspect the shape with FreeCAD Python. Export STEP for solid exchange. Export only the intended bodies to STL, with recorded linear and angular tessellation settings. Check that the exported mesh is closed and its slicer dimensions match the solid.
- For an FFF preview, run a separate slicer with a named printer and filament profile. Compare layer count, time, filament and support under the same slicer version, profile and orientation. Keep estimator output separate from physical fit and print results.
- For intake validation, empirical tolerance lookup, and DFM overhang/preview checks before modeling, consult [print-forge-dfm](../print-forge-dfm/SKILL.md).
- Export checked STEP/STL meshes before handing off to your FFF slicer (Bambu Studio / OrcaSlicer / PrusaSlicer).

## Logo stamps and image relief

- Confirm the finished size, which regions should transfer ink, and whether a border should print. Prefer vector artwork or a deliberate trace for fine features. Treat raster upsampling as smoothing. Overlay any reconstruction against the source before using it as production geometry.
- Mirror the contact artwork once, then verify the face and predicted imprint against an asymmetric feature. Inspect stroke continuity, holes, gaps and coplanarity of contact surfaces at the finished size.
- Audit a supplied STL before rebuilding: measure XYZ bounds, identify the backing and relief planes, inspect the contact surface and mounting geometry, and check winding, closure and connected components. Preserve the original. If resizing only the face footprint, scale in XY and keep relief height independent.
- For an integrated handle or mounting boss, perform a real solid union and confirm the intended shell count. For a split print, export the head and handle separately in stable orientations and keep the connector from breaking through the logo face.

[FreeCAD features and exchange formats](https://www.freecad.org/features.php)
