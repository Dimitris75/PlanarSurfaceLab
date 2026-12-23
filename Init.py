# SPDX-License-Identifier: LGPL-2.1-or-later
# SPDX-FileCopyrightText: 2026 Dimitrios Pana <dimitriospana75@gmail.com>
# Planar Surface Lab: nothing to set up without the GUI.

import FreeCAD

# Shown in the Test workbench; from a shell:
#   freecadcmd -t planar_surface_lab.tests.TestPlanarSurfaceLab
FreeCAD.__unit_test__ += ["planar_surface_lab.tests.TestPlanarSurfaceLab"]
