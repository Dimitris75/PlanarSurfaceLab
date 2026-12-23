# SPDX-License-Identifier: LGPL-2.1-or-later
# SPDX-FileCopyrightText: 2026 Dimitris75 <dimitriospana75@gmail.com>
"""
The Avoid Geometry tab: Avoid Geometry and Fill Holes, beside Base Geometry.

The op declares FeatureLocations, and its page returns this one from
taskPanelBaseLocationPage(), as Pocket Shape does for its Extensions tab.
"""

import os

import FreeCAD
import FreeCADGui
from PySide import QtGui

import Path
import Path.Op.Gui.Base as PathOpGui
import planar_surface_lab.resources_rc  # noqa: F401  the Addon's icons

translate = FreeCAD.Qt.translate

Path.Log.setLevel(Path.Log.Level.INFO, Path.Log.thisModule())

PANEL_UI = os.path.join(os.path.dirname(__file__), "resources", "panels", "PageSelections.ui")

# What each list takes: Avoid also closed loops of edges, Fill Holes faces only
ACCEPTED = {"AvoidGeometry": ("Face", "Edge"), "FillHoleFaces": ("Face",)}

# Data roles of a list entry: the linked object and its sub-element name
DataObject = PathOpGui.TaskPanelBaseGeometryPage.DataObject
DataObjectSub = PathOpGui.TaskPanelBaseGeometryPage.DataObjectSub


class TaskPanelSelectionsPage(PathOpGui.TaskPanelPage):
    """Avoid Geometry (every strategy) and Fill Holes (Z-Level and Surface Scan)."""

    def getForm(self):
        return FreeCADGui.PySideUic.loadUi(PANEL_UI)

    def initPage(self, obj):
        self.setTitle(translate("CAM_PlanarSurfaceLab", "Avoid Geometry"))
        # CAM shows icon-only tabs when the panel is narrow
        self.setIcon(":/icons/PlanarSurfaceLabSelections.svg")
        # Each list with its property: the add / remove / clear actions below
        # work on any of them
        self.lists = {
            "AvoidGeometry": self.form.avoidList,
            "FillHoleFaces": self.form.fillList,
        }

    def setFields(self, obj):
        for prop in self.lists:
            self._fillList(obj, prop)
        self._updateFillVisibility(obj)

    def registerSignalHandlers(self, obj):
        self.form.avoidList.itemSelectionChanged.connect(lambda: self.highlight("AvoidGeometry"))
        self.form.addAvoid.clicked.connect(lambda: self.addSelected("AvoidGeometry"))
        self.form.removeAvoid.clicked.connect(lambda: self.removeEntries("AvoidGeometry"))
        self.form.clearAvoid.clicked.connect(lambda: self.clearList("AvoidGeometry"))

        self.form.fillList.itemSelectionChanged.connect(lambda: self.highlight("FillHoleFaces"))
        self.form.addFill.clicked.connect(lambda: self.addSelected("FillHoleFaces"))
        self.form.removeFill.clicked.connect(lambda: self.removeEntries("FillHoleFaces"))
        self.form.clearFill.clicked.connect(lambda: self.clearList("FillHoleFaces"))

    def updateData(self, obj, prop):
        if prop == "Strategy":
            self._updateFillVisibility(obj)
        elif prop in self.lists:
            self._fillList(obj, prop)

    def updateSelection(self, obj, selection):
        # Add only while something the list takes is selected
        subs = [sub for sel in selection for sub in (sel.SubElementNames or [])]
        self.form.addAvoid.setEnabled(any(s.startswith(ACCEPTED["AvoidGeometry"]) for s in subs))
        self.form.addFill.setEnabled(any(s.startswith(ACCEPTED["FillHoleFaces"]) for s in subs))

    # ---- Helpers ----

    def _updateFillVisibility(self, obj):
        self.form.fillGroup.setVisible(obj.Strategy in ("ZLevelHybrid", "SurfaceScan"))

    def _fillList(self, obj, prop):
        """Shows obj.prop in its list, one entry per face."""
        widget = self.lists[prop]
        widget.blockSignals(True)
        widget.clear()
        for base, subs in getattr(obj, prop):
            for sub in subs:
                item = QtGui.QListWidgetItem(f"{base.Label}.{sub}")
                item.setData(DataObject, base)
                item.setData(DataObjectSub, sub)
                widget.addItem(item)
        widget.blockSignals(False)

    # ---- List actions ----

    def highlight(self, prop):
        """Selects the list's chosen entries in the 3D view."""
        FreeCADGui.Selection.clearSelection()
        for item in self.lists[prop].selectedItems():
            FreeCADGui.Selection.addSelection(item.data(DataObject), item.data(DataObjectSub))

    def addSelected(self, prop):
        """Adds the faces (or, for Avoid, edges) selected in the 3D view to obj.prop."""
        added = False
        for sel in FreeCADGui.Selection.getSelectionEx():
            if not hasattr(sel.Object, "Shape"):
                continue
            for sub in sel.SubElementNames:
                if sub.startswith(ACCEPTED[prop]):
                    added |= self.obj.Proxy.addFeature(self.obj, prop, sel.Object, sub)
        if added:
            self._fillList(self.obj, prop)
            self.setDirty()

    def removeEntries(self, prop):
        """Removes the list's chosen entries from obj.prop."""
        widget = self.lists[prop]
        for item in widget.selectedItems():
            widget.takeItem(widget.row(item))
        links = []
        for row in range(widget.count()):
            item = widget.item(row)
            links.append((item.data(DataObject), str(item.data(DataObjectSub))))
        setattr(self.obj, prop, links)
        self._fillList(self.obj, prop)
        self.setDirty()

    def clearList(self, prop):
        setattr(self.obj, prop, [])
        self._fillList(self.obj, prop)
        self.setDirty()
