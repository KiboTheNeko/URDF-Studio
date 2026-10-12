"""Adds "Send to URDF Studio" to the File toolbar and File menu of every workbench."""
import FreeCADGui
import urdfstudio_gui


class URDFStudioManipulator:
    def modifyToolBars(self):
        return [{"append": "URDFStudio_Send", "toolBar": "File"}]

    def modifyMenuBar(self):
        return [{"insert": "URDFStudio_Send", "menuItem": "Std_Export", "after": ""}]


FreeCADGui.addCommand("URDFStudio_Send", urdfstudio_gui.SendToURDFStudio())
FreeCADGui.addWorkbenchManipulator(URDFStudioManipulator())
