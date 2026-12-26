"""Rear-facing die. Drawing X (before frames.exchange_x) increases to the viewer's left from the rear."""
from pathlib import Path
import FreeCAD as F, Part
from matplotlib.textpath import TextPath
from matplotlib.font_manager import FontProperties
from matplotlib.path import Path as MP
V=F.Vector

def die(P):
    mark=P['rear_mark']
    assert 0.4<=mark['depth']<=P['wall']-1.79
    font=FontProperties(fname=mark['font'])
    z=P['depth']-mark['depth']
    pieces=[];cursor=0
    for ch in mark['text']:
        path=TextPath((0,0),ch,prop=font,size=mark['em'])
        bounds=path.get_extents()
        loops=[]
        for coords,code in path.iter_segments(curves=True,simplify=False):
            pt=coords.reshape(-1,2)
            if code==MP.MOVETO:
                bump=mark['dot_lift'] if ch=='i' and pt[0,1]>mark['em']*.57 else 0
            vs=[V(float(x-bounds.x0+cursor),float(y+bump),z) for x,y in pt]
            if code==MP.MOVETO:
                edges=[];start=last=vs[0]
            elif code==MP.CLOSEPOLY:
                if (last-start).Length>1e-7:edges.append(Part.makeLine(last,start))
                wire=Part.Wire(edges)
                assert wire.isClosed()
                loops.append(wire)
            else:
                if code==MP.LINETO:
                    if (vs[-1]-last).Length>1e-7:edges.append(Part.makeLine(last,vs[-1]))
                else:
                    curve=Part.BezierCurve();curve.setPoles([last]+vs)
                    edges.append(curve.toShape())
                last=vs[-1]
        face=Part.makeFace(loops,'Part::FaceMakerBullseye')
        pieces.extend(face.extrude(V(0,0,mark['depth']+.2)).Solids)
        cursor+=bounds.width+mark['letter_gap']
    punch=Part.makeCompound(pieces)
    punch.rotate(V(),V(0,1,0),180)
    b=punch.optimalBoundingBox(False)
    punch.translate(V(mark['x']-b.Center.x,mark['y']-b.Center.y,z-b.ZMin))
    assert punch.isValid() and len(punch.Solids)==11
    return punch

