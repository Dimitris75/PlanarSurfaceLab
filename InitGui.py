# SPDX-License-Identifier: LGPL-2.1-or-later
# SPDX-FileCopyrightText: 2026 Dimitris75 <dimitriospana75@gmail.com>
"""Adds the Planar Surface Lab command to the CAM workbench."""

import FreeCADGui

# The icons, registered now: a restored document's tree shows them before
# the CAM workbench is opened
import planar_surface_lab.resources_rc  # noqa: F401


class PlanarSurfaceLabManipulator:
    """Puts CAM_PlanarSurfaceLab in CAM's operations toolbar and menu."""

    def _cam_active(self):
        # By its class: FreeCAD calls the manipulator while a workbench is
        # still being set up, before its name() works
        if type(FreeCADGui.activeWorkbench()).__name__ != "CAMWorkbench":
            return False
        # The CAM workbench is loaded now: registering the command can import it
        import planar_surface_lab.gui  # noqa: F401

        return True

    def modifyToolBars(self):
        if not self._cam_active():
            return []
        return [{"append": "CAM_PlanarSurfaceLab", "toolBar": "New Operations"}]

    def modifyMenuBar(self):
        if not self._cam_active():
            return []
        return [{"insert": "CAM_PlanarSurfaceLab", "menuItem": "CAM_Pocket3D", "after": ""}]


FreeCADGui.addWorkbenchManipulator(PlanarSurfaceLabManipulator())
