"""Interface between front-view drawing dimensions and right-handed manufacturing geometry."""
from FreeCAD import Vector
def exchange_x(s):
    # Dimensional X goes right looking at the bear's face; Y up and depth
    # away from viewer. CAD +Z points to rear, so CAD +X goes to rear-view right.
    # This reflection is its own inverse. Never apply after print_pose rotation.
    return s.mirror(Vector(),Vector(1,0,0))
