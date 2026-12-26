# Planar Surface Lab

An experimental Planar Surface operation for FreeCAD's CAM workbench: a test
ground for Planar Surface features that are not in FreeCAD yet.

It runs next to FreeCAD's own Planar Surface, which it leaves untouched: both
can be used in the same Job.

## Requirements

FreeCAD 26.3 or later, with the CAM workbench.

The C++ helpers (`surface_generator`) come from the installed FreeCAD; the
Addon itself is pure Python.

## Installing

Through the Addon Manager, as a custom repository:

1. **Edit → Preferences → Addon Manager**: under Custom repositories, press
   **+** and enter
   - Repository URL: `https://github.com/Dimitris75/PlanarSurfaceLab`
   - Branch: `main`
2. Restart FreeCAD, open **Tools → Addon Manager**, find **Planar Surface Lab**
   and install it.
3. Restart FreeCAD again.

Or copy this folder into FreeCAD's `Mod` folder and restart FreeCAD.

## Using it

In the CAM workbench: **Planar Surface (Lab)**, in the New Operations toolbar
and in the CAM menu next to the 3D operations. The operation is labelled
`PlanarSurfaceLab` in the tree.

User Manual - https://forum.freecad.org/uploads/short-url/pN6Vg0dHAJuLzXlWxagrHi6OexP.pdf

## Tests

In the Test workbench, or from a shell:

    freecadcmd -t planar_surface_lab.tests.TestPlanarSurfaceLab

## Layout

- `planar_surface_lab/op.py`: the operation
- `planar_surface_lab/gui.py`: the task panel and the command
- `planar_surface_lab/selections.py`: the Avoid Geometry tab (with Fill Holes)
- `planar_surface_lab/boundary_preview.py`: the boundary preview
- `planar_surface_lab/generator/`: the Addon's own copies of the Planar
  Surface generators
- `planar_surface_lab/resources/`: panels and icons; `resources_rc.py`
  registers the icons (see its header to rebuild it after changing one)
- `planar_surface_lab/tests/`: tests

## Origin and credits

Planar Surface Lab is derived from the CAM workbench of FreeCAD
(https://www.freecad.org). Most of its code (the Planar Surface generators,
the operation, its task panel, the tests and the icons) comes from FreeCAD,
or from changes prepared for it, and remains the work of its authors and the
FreeCAD contributors. The original copyright and licence notices are kept in
each file.

It is not part of FreeCAD and is not maintained or endorsed by the FreeCAD
project: please report problems with the Addon here, not to FreeCAD.

## Disclaimer

Planar Surface Lab is free software, released under the GNU Lesser General
Public License 2.1 or later (see `LICENSE`). It is experimental and is
distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
without even the implied warranty of MERCHANTABILITY or FITNESS FOR A
PARTICULAR PURPOSE.

You use it at your own risk. Toolpaths it generates may be wrong: check every
toolpath (simulate it, and dry-run it above the part) before you run it on a
machine. The authors accept no responsibility for damage to machines, tools,
material or people.
