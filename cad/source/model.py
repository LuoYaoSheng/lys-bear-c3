"""FreeCAD/OCC source. Design dimensions use front view. Convert once at the CAD output boundary."""
import json, math, sys, os
from frames import exchange_x
from pathlib import Path
import FreeCAD as F, Part, MeshPart
from FreeCAD import Vector as V
ROOT=Path(__file__).resolve().parents[1]
P=json.loads((ROOT/'source/parameters.json').read_text())
# Read caliper endpoints, including the user correction that both spans
# are clear distances. Derived values in parameters.json are cached for
# drawings. Stop on stale entries rather than slicing mismatched views.
def measured_geometry(data):
    q=data['caliper_mm']; board=data['pcb']; ctrl=data['power']; ear=data['speaker']['a_ear_mount']
    w,h=board['w'],board['h']
    L=q['C3']+q['C2']/2; pitch=q['C1']+q['C2']; top=q['C4']+q['C2']/2
    ds=(q['D1']+q['D2'])/2
    def update(obj,**fields):
        def vals(value):
            if isinstance(value,list):
                return sum((vals(v) for v in value),[])
            return [value]
        for k,value in fields.items():
            assert all(abs(x-y)<1.e-6 for x,y in zip(vals(obj[k]),vals(value))), (k,value)
            obj[k]=value
    update(board,holes=[[L/w,1-top/h],[(L+pitch)/w,1-top/h]],hole_r=q['C2']/2,
           key_y_fraction=(q['A1']-q['A2']/2)/h,key_height=q['A2'], key_projection=q['A3_free']-w,
           power_y_fraction=(q['B1_up']+q['B1_down']-q['B2'])/(2*h))
    update(data['key'],switch_stroke=round(q['A3_free']-q['A3_click'],4))
    update(ctrl,throw=round(q['B1_up']-q['B1_down'],4),lug_y=q['B2'],projection=round(q['B3']-w,4))
    update(ear,hole_centers=[-ds,ds],hole_radius=q['D2']/2)
measured_geometry(P)
def box(x,y,z,w,h,d): return Part.makeBox(w,h,d,V(x,y,z))
def cyl(x,y,z,r,d,axis=(0,0,1)): return Part.makeCylinder(r,d,V(x,y,z),V(*axis))
def shifted(s,x,y,z):
    t=s.copy(); t.translate(V(x,y,z)); return t
def rr(x,y,z,w,h,d,r):
    s=box(x,y,z,w,h,d)
    return s.makeFillet(r,[e for e in s.Edges if e.BoundBox.ZLength>d-.001])
def softened(s,z,r):
    return s.makeFillet(r,[e for e in s.Edges if e.BoundBox.ZLength<1e-5 and abs(e.CenterOfMass.z-z)<.001])
def fuse(shapes): return shapes[0].multiFuse(shapes[1:]).removeSplitter() if len(shapes)>1 else shapes[0]
def subtract(s,holes): return s.cut(Part.makeCompound(holes)).removeSplitter() if holes else s
def line(a,b,r):
    d=V(*b)-V(*a)
    return Part.makeCylinder(r,d.Length,V(*a),d)
def cable(points,r):
    return fuse([line(a,b,r) for a,b in zip(points,points[1:])] + [Part.makeSphere(r,V(*p)) for p in points[1:-1]])
def ellipse(x,y,z,rx,ry,d,angle=0):
    e=Part.Ellipse(V(0,ry,0),V(rx,0,0),V(0,0,0)) if ry>=rx else Part.Ellipse(V(rx,0,0),V(0,ry,0),V(0,0,0))
    s=Part.Face(Part.Wire([e.toShape()])).extrude(V(0,0,d))
    s.rotate(V(),V(0,0,1),angle); return shifted(s,x,y,z)
def arcslot(cx,cy,r,start,end,width):
    def point(rad,deg): return V(cx+rad*math.cos(math.radians(deg)),cy+rad*math.sin(math.radians(deg)),-.5)
    mid=(start+end)/2; a=r+width/2;b=r-width/2
    wire=Part.Wire([Part.Arc(point(a,start),point(a,mid),point(a,end)).toShape(),Part.makeLine(point(a,end),point(b,end)),Part.Arc(point(b,end),point(b,mid),point(b,start)).toShape(),Part.makeLine(point(b,start),point(a,start))])
    return fuse([Part.Face(wire).extrude(V(0,0,1.1))]+[cyl(p.x,p.y,-.5,width/2,1.1) for p in (point(r,start),point(r,end))])
def prism(points,z,d):
    vs=[V(x,y,z) for x,y in points];return Part.Face(Part.makePolygon(vs+[vs[0]])).extrude(V(0,0,d))
w,h,D,t,seam=P['width'],P['body_height'],P['depth'],P['wall'],P['split']
def section(off,z,d):
    return rr(-w/2+off,off,z,w-2*off,h-2*off,d,P['corner']-off)
outer=section(0,0,D)
outer=outer.makeChamfer(3.25,[e for e in outer.Edges if e.BoundBox.ZLength<1e-5 and abs(e.CenterOfMass.z)<.001])
outer=outer.makeChamfer(3.25,[e for e in outer.Edges if e.BoundBox.ZLength<1e-5 and abs(e.CenterOfMass.z-D)<.001])
inner=section(t,t,D-2*t)
shell=outer.cut(inner)
front=shell.common(box(-60,-5,-1,120,90,seam+1))
back=shell.common(box(-60,-5,seam,120,90,D-seam+1))
ears=[]
for x in [-P['ear_x'],P['ear_x']]:
    # A continuous bed-side ring carries the inner ear arch.
    ear=softened(cyl(x,P['ear_y'],0,P['ear_radius'],1+P['ear_depth']),1+P['ear_depth'],3)
    ear=ear.makeChamfer(1.6,[e for e in ear.Edges if e.BoundBox.ZMax<1e-5])
    bowl=Part.makeCone(8.25,3.85,4.5,V(x,65,-.1),V(0,0,1))
    ears.append(ear.cut(bowl))
front=fuse([front]+ears)
# Ears must not occupy the cavity used by the upper board.
front=front.cut(inner).removeSplitter()
my,mr=P['mouth_y'],P['mouth_radius']
groove=cyl(0,my,-1,mr+.4,1.65).cut(cyl(0,my,-2,mr-.4,4))
facial=[groove]
for sign in [-1,1]:
    facial.append(ellipse(15.8*sign,46.2,-1,1.85,3.25,1.6))
    for offset in [-1.65,1.65]: facial.append(ellipse(sign*24+offset,40.1,-1,.72,2.15,1.55,-34))
nose=prism([(-3.45,41.5),(3.45,41.5),(2.85,40.0),(.6,37.8),(-.6,37.8),(-2.85,40.0)],-1,1.65)
nose=nose.makeFillet(.55,[e for e in nose.Edges if e.BoundBox.ZLength>1.5])
facial.extend([nose,arcslot(-3,38.55,3.2,205,346,1.0),arcslot(3,38.55,3.2,194,335,1.0)])
hole_xy=[(0,my-1.7)]
for r,n in P['holes_rings']:
    for i in range(n):
        a=2*math.pi*(i+.5*(n%2))/n
        x,y=r*math.cos(a),my-1.7+r*math.sin(a)
        if y<34.4 or abs(x)>7.5: hole_xy.append((x,y))
front=subtract(front,facial+[cyl(x,y,-2,P['hole_radius'],10) for x,y in hole_xy])
pcb=P['pcb']; sx=pcb['cx']; yb=pcb['bottom']; bw,bh=pcb['w'],pcb['h']; bz=pcb['z'];xl=sx-bw/2; xr=sx+bw/2
ky=yb+bh*pcb['key_y_fraction']; py=yb+bh*pcb['power_y_fraction']; kz=pcb['switch_z']
hx=[(xl+a*bw,yb+b*bh) for a,b in pcb['holes']]
screw=P['screw']; pilot=screw['pilot_radius']; posts=screw['lid_positions']
# Common lid screw posts span from face to the clearance bore in the rear cap.
frontitems=[];backitems=[];frontcuts=[];backcuts=[]
def xz_profile(points,y,span):
    vertices=[V(x,y,z) for x,z in points]
    return Part.Face(Part.makePolygon(vertices+[vertices[0]])).extrude(V(0,span,0))

for x,y in posts:
    frontitems.append(cyl(x,y,1.8,3.25,seam-1.8))
    frontcuts.append(cyl(x,y,seam-6,pilot,8))
    backitems.append(cyl(x,y,seam,3.25,D-seam-.9))
    # Two perpendicular 0.2 mm bridge courses close the counterbore
    # before the round shank clearance. The two bearing strips stay flush.
    seat_level=seam+3
    counter=cyl(x,y,seat_level,2.45,D-seam)
    throat=cyl(x,y,seat_level-.2,2.45,.3).common(box(x-2.6,y-1.2,seat_level-.3,5.2,2.4,.5))
    pilot_step=box(x-1.2,y-1.2,seat_level-.4,2.4,2.4,.35)
    through=cyl(x,y,seam-.1,1.2,D-seam+1)
    backcuts.append(fuse([counter,throat,pilot_step,through]))
# Relieve the lower lip behind the circular speaker frames, preserving the outer wall.
lip=section(t+.25,seam-.8,2.5).cut(section(t+1.65,seam-1,4))
# lip anchors penetrate front inner wall below the seam
lip_base=section(t-.65,seam-1.4,1.4).cut(section(t+1.65,seam-1.6,2))
entry_relief=box(-7,t-.01,seam-4,22.5,2.5,7)
def profile_wire(offset,z):
    return min(section(offset,z,.1).Faces,key=lambda f:f.CenterOfMass.z).OuterWire
ramp_void=Part.makeLoft([profile_wire(t-.03,seam-3.8),profile_wire(t+1.65,seam-1.4)],True)
ramp=section(t-.5,seam-3.8,2.4).cut(ramp_void)
# Panel datum and rear wall. The bottom is now a continuous cabinet wall.
lip_indices=range(len(frontitems),len(frontitems)+3)
frontitems.extend([lip.cut(entry_relief),lip_base.cut(entry_relief),ramp.cut(entry_relief)])
usb=P['usb']
ux,uy=usb['panel_x'],usb['panel_y']
fw,fh=usb['flange']
ww,wh=usb['window']
clear=usb['flange_clearance']
face_z=D-usb['panel_depth']
panel_axes=[(ux+side*usb['pitch']/2,uy) for side in (-1,1)]
# Flat load-bearing shelves and two deep pilots. The short transverse
# bridge strips are built before the pilot's perimeter closes.
backitems.append(rr(ux-fw/2-1.2,uy-fh/2-1.2,face_z-2.0,fw+2.4,fh+2.4,2.2,1.3))
for x,y in panel_axes:
    backitems.append(cyl(x,y,face_z-5.5,2.45,5.7))
pocket=box(ux-fw/2-clear,uy-fh/2-clear,face_z,fw+2*clear,fh+2*clear,3)
passage=rr(ux-ww/2,uy-wh/2,face_z-6,ww,wh,7,.55)
# Project the cable window all the way to the two pocket edges on
# its first bridge layer, then close the long edges on ~45-degree ramps.
def aperture_frame(z,height):
    blank=box(ux-ww/2,uy-height/2,z,ww,height,.01)
    return min(blank.Faces,key=lambda f:f.CenterOfMass.z).OuterWire
mouth_relief=Part.makeLoft([aperture_frame(face_z-1.6,wh-.1),
                            aperture_frame(face_z-.2,fh+2*clear),
                            aperture_frame(face_z+.1,fh+2*clear)],True,True)
port_cutters=[pocket,passage,mouth_relief]
for x,y in panel_axes:
    port_cutters.extend([cyl(x,y,face_z-4.65,pilot,5.0),
                         box(x-pilot,y-fh/2-clear,face_z-.2,2*pilot,fh+2*clear,.3),
                         box(x-pilot,y-pilot,face_z-.4,2*pilot,2*pilot,.25)])
backcuts.append(fuse(port_cutters))
# Edge stops accept both directions of USB load without loading the USB shell.
for x,y in hx:
    frontitems.append(cyl(x,y,1.8,1.95,bz-1.8))
    frontcuts.append(cyl(x,y,bz-6,screw['board_pilot']/2,8))
stop_gap=pcb['stop_gap']
# Close the rear edge stop through the gap between USB and battery
# connectors, after the board has seated. The L return backs up a bare
# laminate strip and gives clearance to the USB retention tabs.
gap_left=sx+pcb['usb_w']/2
gap_right=xl+pcb['battery_center_from_left']-pcb['socket_size'][0]/2
shoe_center=(gap_left+gap_right)/2
shoe_left=shoe_center-.95
shoe_bottom=bz-.35
shoe_edge=yb-pcb['lower_end_gap']
shoe_length=D-1.4-shoe_bottom
shoe=box(shoe_left,shoe_edge-3,shoe_bottom,1.9,3,shoe_length)
heel_z=bz+pcb['t']+.50
heel=box(shoe_left,shoe_edge-.35,heel_z,1.9,2.55,D-1.4-heel_z)
backitems.append(fuse([shoe,heel]))
# The right-side bearing is in the component-free edge strip between
# the two switches, with a diagonal web to the side wall.
ledge_y=py+8.25
bearing=xz_profile([(xr-1.1,bz-1.25),(38.25,bz-10.2),
                    (38.25,bz),(xr-1.1,bz)],ledge_y,2.6)
lateral=box(xr+stop_gap,ledge_y,bz-.25,38.25-xr-stop_gap,2.6,1.45)
frontitems.extend([bearing,lateral])
# R13d. Edge rails stay outside the populated side. Both are rooted on the
# floor with a 0.45 mm lead-in and a ramp clear of solder below the edge.
for low,high in pcb['edge_stations']:
    u=xr+pcb['guide_x']; rail_outer=34.32
    cheek=xz_profile([(u+.55,1.85),(rail_outer,1.85),(rail_outer,bz+1.8),
        (u+.48,bz+1.8),(u,bz+1.22),(u,bz-.12),(u+.55,bz-.67)],low,high-low)
    frontitems.append(cheek)
# Clear the square upper corner through the front lip throughout insertion.
# Keep the relief inside the wall and retain both mounting-pilot axes.
frontcuts.append(box(xr-1.9,yb+bh-1.6,bz+pcb['t']-.16,2.38,2.06,seam+3-bz))
# Clearance between the antenna package and the neighboring round support.
frontcuts.append(box(xr-9.4,yb+bh-3.05,bz-1.63,5.16,2.8,1.85))
# Short, top-entry acoustic path. The sloped foot prints outwards from
# the wall; the two bores meet inside the block above the microphone.
mic=P['mic']
mx=xl+mic['from_left']
mi_y=yb+bh-mic['from_top']
land_z=bz-mic['package_height']-mic['face_gap']
inlet_z=land_z-mic['turn_length']
radius=mic['bore_diameter']/2
half=radius+mic['wall']
def wall_ledge(x,width,lower_y,land,back_edge):
    # A 1:1 backed ledge under the top wall, in housing coordinates.
    root_y=h-t+.35
    outline=[V(x,root_y,land-(root_y-lower_y)),V(x,lower_y,land),
             V(x,lower_y,back_edge),V(x,root_y,back_edge)]
    return Part.Face(Part.makePolygon(outline+[outline[0]])).extrude(V(width,0,0))

frontitems.append(wall_ledge(sx+2,2.2,yb+bh+stop_gap,bz-1.4,bz+.9))
frontitems.append(wall_ledge(mx-half,2*half,mi_y-half,inlet_z-half,land_z))
turn=V(mx,mi_y,inlet_z)
inlet=cyl(mx,mi_y,inlet_z,radius,h-mi_y+1,(0,1,0))
outlet=cyl(mx,mi_y,inlet_z,radius,land_z-inlet_z+1)
frontcuts.append(fuse([inlet,outlet,Part.makeSphere(radius,turn)]))
# Front acoustic chamber common to all variants; narrow rim with gasket land.
sp=P['speaker']; sy=sp['center_y']; seat=sp['seat_z']; mount=sp['mount_x']
rim=cyl(0,sy,1.8,21.6,seat-1.8).cut(cyl(0,sy,1.7,20.1,seat))
frontitems.append(rim)
for x in [-mount,mount]:
    frontitems.append(cyl(x,sy,1.8,3.25,seat-1.8))
    frontcuts.append(cyl(x,sy,1.7,pilot,seat))
key=P['key']
flange_x=key['shoulder_x']; key_seat=flange_x+key['shoulder_t']
fg=key['flange']; neck=key['radius']; drop=key['depth']/2
kclear=key['slide_gap']; button_end=w/2+key['protrusion']
taper=key['taper']
# Both slides use rear-open tracks. No clip has to squeeze past a stop.
def local_prism(points,z0,height):
    return prism([(x,ky+y) for x,y in points],z0,height)
def mirror_y(profile):
    return profile+[(x,-y) for x,y in reversed(profile)]
def foundation(y0,y1,x0,z0,z_top):
    return xz_profile([(x0,z0),(38.6,z0-(38.6-x0)),(38.6,z_top),(x0,z_top)],y0,y1-y0)
kbed=kz-drop-kclear
# A gusseted floor ties the two stroke abutments directly into the cheek.
key_base=foundation(ky-fg-kclear-1.22,ky+fg+kclear+1.22,33.13,kbed-.62,kbed)
frontitems.append(key_base)
# Two flat fences constrain roll and center the flange along its whole depth.
for direction in (-1,1):
    y0=ky+direction*(fg+kclear+.61)-.61
    frontitems.append(foundation(y0,y0+1.22,34.25,kbed-.62,seam))
# The two stops straddle the pin and bear on the internal flange near its centre.
# Their flat landing ends are short in Z to keep an off-centre press effective.
stop_x=flange_x-key['travel']
stop_lo,stop_hi=key['stop_band']
wing_x=stop_x-key['wing_relief']
mid_half=key['mid_width']/2
# The front (low Z) contact is outside the pin envelope. Its bearing face
# is near Y=0, so an off-centre press does not meet the old outer corner first.
primary=xz_profile([(33.13,kbed-.53),(stop_x-.5,kbed-.53),(stop_x-.5,kz-2.7),
                 (stop_x,kz-2.2),(stop_x,kz-1.32),(33.13,kz-1.32)],ky-mid_half,2*mid_half)
stops=[primary]
for direction in (-1,1):
    y0=ky+(stop_lo if direction==1 else -stop_hi)
    stop=xz_profile([(33.13,kbed-.53),(wing_x-.44,kbed-.53),
        (wing_x-.44,kz-1.50),(wing_x,kz-.95),(wing_x,kz+key['wing_z']),(33.13,kz+key['wing_z'])],y0,stop_hi-stop_lo)
    stops.append(stop)
frontitems.extend(stops)
# Recess the outside wall. Angled shoulder flanks are self-supporting on the cap.
route=mirror_y([(34.0,fg+kclear),(key_seat,fg+kclear),(key_seat,neck+taper+.31),
         (key_seat+taper,neck+kclear),(38.54,neck+kclear),(40,neck+kclear+.30),(42,neck+kclear+.30)])
# Construct guide from continuous sides first, cut the open T outline before adding stops.
cheek=foundation(ky-fg-kclear-.75,ky+fg+kclear+.75,34.32,kbed-.65,seam)
frontitems.append(cheek.cut(local_prism(route,kbed-.03,18)))
# Cut the original wall and the lip only. Keep the matching stop surfaces intact.
kroute=local_prism(route,kbed,D-kbed+3)
front=front.cut(kroute)
frontitems=[q.cut(kroute) if j in lip_indices else q for j,q in enumerate(frontitems)]
# Rectangular flange and a rounded finger face, extruded in Z. Its rear edges 
# are captive between the front runway and a short tongue of the lid.
shape2d=mirror_y([(flange_x,fg),(key_seat,fg),(key_seat,neck+taper),
          (key_seat+taper,neck),(button_end,neck)])
crown=local_prism(shape2d,kz-drop,2*drop)
crown=crown.makeFillet(.87,[e for e in crown.Edges if e.BoundBox.ZLength>2*drop-.01 and e.CenterOfMass.x>button_end-.01])
tip=xr+pcb['key_projection']+key['rest_gap']
pin=cyl(tip,ky,kz,key['pin_radius'],flange_x-tip+.25,(1,0,0))
button=fuse([crown,pin])
# Seat the two back tongues within, not over, the moving stroke.
plug_end=kz+drop+kclear
tongue=local_prism(mirror_y([(36.2,neck-.16),(39.79,neck-.16)]),plug_end,seam+1.25-plug_end)
backitems.append(tongue.common(outer))
# Allow clear movement at the lip and at the outer corner.
backcuts.append(box(33,ky-6.1,kz-6,3.10,12.2,seam+1.98-kz+6))
power=P['power']
limit=power['limit']
button_half=power['thumb_height']/2
switch_gap=power['guide_gap']
button_width=power['width_z']
slider_z=kz-button_width/2
flange_inside=35.2
flange_outer=36.6
fork_half=power['lug_y']/2+power['fork_gap']
slider_blank=box(flange_inside,py-6.2,slider_z,1.4,12.4,button_width)
thumb=rr(flange_outer-.3,py-button_half,slider_z,w/2+power['stickout']-flange_outer+.3,
         2*button_half,button_width,.65)
fork_x=xr+power['tip_offset']
prongs=[box(fork_x,py+dy,slider_z,35.4-fork_x,1.1,button_width)
        for dy in (-fork_half-1.1,fork_half)]
slider=fuse([slider_blank,thumb]+prongs)
for yoff in (-1.35,0,1.35):
    slider=slider.cut(cyl(w/2+power['stickout']+.12,py+yoff,slider_z-.1,.42,button_width+.2))

# Transfer the user's tested Dot6 tooling, including the asymmetric lead-in.
# The fork opening in the original blank is referenced to the recorded B2.
fit = power['fitted_slider']
tip_width = fit['working_tip_width_assumed']
tip_center_y = py + (power['lug_y'] - tip_width) / 2
slider_shift = tip_center_y - py - fit['slot_offset_y']
working_gap = (fit['slot_width'] - tip_width) / 2


def finish_power_slider(blank):
    """Cut the dot pattern in manufacturing coordinates to retain the tested mesh."""
    bounds = blank.BoundBox
    additions = []
    for side in (-1, 1):
        outer = py + side * (fork_half + .02)
        inner = py + fit['slot_offset_y'] + side * fit['slot_width'] / 2
        lip = py + side * fork_half
        profile = [
            V(-flange_inside, outer, bounds.ZMin),
            V(-flange_inside, inner, bounds.ZMin),
            V(-flange_inside, inner, bounds.ZMax - fit['entry_depth']),
            V(-flange_inside, lip, bounds.ZMax),
            V(-flange_inside, outer, bounds.ZMax),
        ]
        face = Part.Face(Part.makePolygon(profile + [profile[0]]))
        additions.append(face.extrude(V(flange_inside - fork_x, 0, 0)))
    shaped = blank.multiFuse(additions).removeSplitter()
    dots = [(-1, -1), (1, 1), (-1, 1), (1, -1), (-1, 0), (1, 0)]
    assert fit['sample'] == len(dots)
    marks = [cyl(-38.78 + x, py + 1.84 * y, bounds.ZMax - .60, .69, .7) for x, y in dots]
    return subtract(shaped, marks)


print_slider = finish_power_slider(exchange_x(slider))
slider = shifted(exchange_x(print_slider), 0, slider_shift, 0)
half_slot=button_half+limit
sbed=slider_z-switch_gap
# Inner fences are carried entirely on the front floor, independent of lid shift.
sbase=foundation(py-7.65,py+7.65,33.1,sbed-.52,sbed)
frontitems.append(sbase)
for side in [-1,1]:
    y0=py+(4.18 if side>0 else -6.55)
    frontitems.append(box(33.1,y0,sbed-.44,flange_inside-33.1-power['guide_inward'],2.37,seam-sbed+.44))
    y1=py+(half_slot if side>0 else -7.65)
    frontitems.append(foundation(y1,y1+7.65-half_slot,flange_outer,sbed-.45,seam))
sroute=fuse([box(flange_outer,py-half_slot,sbed,6,2*half_slot,17),
             box(flange_inside-.02,py-7.65,sbed,flange_outer-flange_inside+.02,15.3,15)])
frontcuts.append(sroute)
send=slider_z+button_width+switch_gap
backitems.append(box(35.58,py-half_slot+.32,send,4.23,2*half_slot-.64,seam+1.20-send))
frontcuts.extend([cyl(x,y,-.1,P['hole_radius'],seat+.2) for x,y in hole_xy if y<7])
front=subtract(fuse([front]+frontitems),frontcuts)
back=subtract(fuse([back]+backitems),backcuts)
# Free rear part prints flat on its back. Installed geometry uses small-deflection
# cantilever profiles with the two contact lands against the keyed flange.
from engraving import die
mark_tool=die(P)
uncut_back=back
back=uncut_back.cut(mark_tool)
assert back.isValid() and len(back.Solids)==1
assert abs(uncut_back.Volume-back.Volume-mark_tool.Volume*P['rear_mark']['depth']/(P['rear_mark']['depth']+.2))<.001
rigid_back=back
beam=key['beam']
root_z=D-t-beam['root_ramp']
beam_L=root_z-kz
def leaves(d):
    # d positive towards -X. Same tip land and loading ramps at all stations.
    pre=beam['preload'];o=flange_x+pre;u=o-beam['nose']
    a=u-beam['thickness']
    pts=[]
    for j in range(15):
        f=j/14; pts.append((root_z-f*beam_L,d*f*f*(3-f)/2))
    xy=[(a-.65,D-1.5),(a-.65,D-t),(a,root_z)]
    xy.extend((a-s,z) for z,s in pts[1:])
    xy.extend([(a-d,kz-1.05),(o-d-.8,kz-1.05),(o-d,kz-.25),(o-d,kz+.25),(u-pts[-2][1],kz+beam_L/14)])
    xy.extend((u-s,z) for z,s in pts[-3::-1])
    xy.extend([(u+.65,D-t),(u+.65,D-1.5)])
    return [xz_profile(xy,ky+sign*beam['pitch']/2-beam['width']/2,beam['width']) for sign in (-1,1)]
def rear_at(d):return fuse([rigid_back]+leaves(d))
rear_free=rear_at(0)
back=rear_at(beam['preload'])
bat=P['battery']
cw,reported_length,ct=bat['cell_whd'];pw,ph,pt=bat['protection_whd']
cx=bat['pouch_center_x']; tray_y=bat['pouch_bottom_y']; cz=bat['base_z']
optional_end_spacer=ph if bat['pouch_includes_protection'] else 0
cy=tray_y+optional_end_spacer
ch=reported_length-optional_end_spacer
g=bat['gap_xy']; wall=bat['wall']; floor_top=cz+bat['floor']
cell_z=floor_top+bat['liner']; cover_z=cell_z+ct+bat['gap_back']
pcm_y=cy+ch
outer_x=cx-cw/2-g-wall;outer_y=tray_y-g-wall
ow=cw+2*(g+wall);oh=reported_length+ph+2*(g+wall)
outer_top=cover_z+bat['cover']
batposts=bat['screw_points']
keepposts=bat['keeper_posts']; ear_top=cz+bat['ear_thickness']
def stadium(a,b,r,z,h):
    length=math.dist(a,b)
    s=box(0,-r,z,length,2*r,h)
    s.rotate(V(),V(0,0,1),math.degrees(math.atan2(b[1]-a[1],b[0]-a[0])))
    return fuse([shifted(s,a[0],a[1],0),cyl(*a,z,r,h),cyl(*b,z,r,h)])
def tray_outline(z,h,base=False):
    body=rr(outer_x,outer_y,z,ow,oh,h,2.5)
    # Upper screws drive only into outboard, closed-bottom barrel bosses.
    tags=[stadium((outer_x+1 if x<outer_x else outer_x+ow-1,y),(x,y),bat['keeper_pillar_r'],z,h) for x,y in keepposts]
    if base:
        tags.extend(stadium((outer_x+1,y) if x<outer_x else (x,pcm_y+ph),(x,y),3.1,z,bat['ear_thickness']) for x,y in batposts)
    return subtract(fuse([body]+tags),[cyl(*post,z-.1,3.85,h+.2) for post in posts])
well=tray_outline(cz,cover_z-cz,True)
well=well.cut(rr(cx-cw/2-g,tray_y-g,floor_top,cw+2*g,reported_length+ph+2*g,cover_z-cz,1.65))
# Open-to-rear lead port. Nothing has to be threaded through a closed hole.
well=well.cut(box(cx+pw/2-1,pcm_y-.2,cell_z+.65,8,ph+.6,13))
# Side notches allow lifting the insulated broad sides by a loose fabric sling.
ribbon_y=cy+ch*.44
for x in [outer_x-.1,cx+cw/2-.1]:
    well=well.cut(box(x,ribbon_y-.5,cell_z+.6,wall+g+.5,7,12))
cover=tray_outline(cover_z,bat['cover'])
# Window is smaller than cell and gives visible confirmation of seating. A separate
# inspection window at the protection end leaves its perimeter protected.
cover=subtract(cover,[rr(cx-7,tray_y+4,cover_z-.1,14,reported_length-8,3,3),
                      rr(cx-6,pcm_y-.25,cover_z-.1,12,ph+.5,3,1.5)])
# A fork on the removable cover straddles the insulated lead over the PCB back.
# The two cheeks end above the board and release with the cover along +Z.
guide_x,guide_y=8.8,pcm_y+ph/2-5.6
guide_top=stadium((cx+cw/2-1,pcm_y+1),(guide_x,guide_y),3.15,cover_z,bat['cover'])
cover=fuse([cover,guide_top])
def guide_fork(s):
    a=(guide_x,guide_y)
    for side in (-1,1):
        # Centerline at guide slopes down and right. Shift cheeks along its normal.
        x=a[0]+side*1.46;y=a[1]+side*2.19
        s=fuse([s,cyl(x,y,bz+4.4,.88,cover_z-bz-4.4+.15)])
    return s
cover=guide_fork(cover)
well=subtract(well,[cyl(x,y,cz-.1,1.22,cover_z-cz+.2) for x,y in batposts])
# Keep the locating collar seat, bridge its shoulder in two crossed layers.
for x,y in batposts:
    outer_land=cyl(x,y,cz-.1,2.34,1.1)
    strip=cyl(x,y,cz+.95,2.34,.25).common(box(x-2.5,y-1.22,cz+.9,5,2.44,.4))
    square=box(x-1.22,y-1.22,cz+1.1,2.44,2.44,.3)
    well=well.cut(fuse([outer_land,strip,square]))
well=subtract(well,[cyl(x,y,cover_z-bat['keeper_pilot_depth'],pilot,bat['keeper_pilot_depth']+.2) for x,y in keepposts])
cover=subtract(cover,[cyl(x,y,cover_z-.1,1.22,bat['cover']+.2) for x,y in keepposts])

well=well.removeSplitter();cover=cover.removeSplitter()
cell=rr(cx-cw/2,cy,cell_z,cw,ch,ct,1.1)
cell=cell.makeFillet(.32,[e for e in cell.Edges if e.BoundBox.ZLength<.001])
wrap=rr(cx-pw/2,pcm_y,cell_z,pw,ph,pt,.7)
protection=rr(cx-pw/2+1,pcm_y+.7,cell_z+1.7,pw-2,ph-1.4,1.8,.4)
wrap=wrap.cut(protection)
# Flush ribbon and liner share the bearing plane, two free ears clear the walls.
ribbon=box(cx-cw/2-.58,ribbon_y,cell_z-.22,cw+1.16,6,.22)
for x in [cx-cw/2-.58,cx+cw/2+.24]:
    ribbon=fuse([ribbon,box(x,ribbon_y,cell_z-.22,.34,6,ct+.92)])
liner=rr(cx-cw/2-.15,tray_y-.2,floor_top,cw+.30,reported_length+ph+.4,bat['liner'],1.3).cut(ribbon)
plug_x=xl+pcb['battery_center_from_left']
speaker_x=xl+pcb['speaker_center_from_left']
socket_y=yb-pcb['connector_overhang']
plug_y=socket_y-pcb['plug_depth']
front_height=round(pcb['populated_total']-pcb['t']-pcb['back_protrusion'],5)
assert front_height>2.64
plug_z=bz-front_height/2
def mated_plug(x):
    w1,d1,h1=pcb['plug_width'],pcb['plug_depth'],pcb['plug_height']
    grip=rr(x-w1/2,plug_y,plug_z-h1/2,w1,d1,h1,.32)
    return fuse([grip,box(x-1.8,socket_y-.02,plug_z-.87,3.6,1.82,1.74)])

def board_socket(x):
    width,depth=pcb['socket_size']
    height=front_height
    block=box(x-width/2,socket_y,bz-height,width,depth,height)
    return block.cut(box(x-1.9,socket_y-.1,plug_z-.98,3.8,2.05,1.96))

housing=mated_plug(plug_x)
# Two conductors share a conservative circular bundle envelope; all coordinates
# describe the harness centerline. End tangent matches the connector exit.
def lead_shape(stroke=0, slack=1.0, path_only=False):
    a=(cx+pw/2-.1,pcm_y+ph/2,cell_z+pt/2)
    k=(guide_x,guide_y,bz+7.3)
    # Two tangent quarter circles form a service U-turn next to the USB bay.
    R=bat['lead_turn_r']; u=R*.55228475; bend_y=plug_y-stroke
    far=plug_z+2*R
    crest=(plug_x-4.5+11*slack,31.8+4*slack,far+3.4*slack)
    ctrl=[
        [a,(a[0]+5,a[1],a[2]),(k[0]-4,k[1]+2.8,k[2]),k],
        [k,(k[0]+4.93,k[1]-3.451,k[2]),(crest[0]-2.28,crest[1]+7.46,crest[2]),crest],
        [crest,(crest[0]+1.23,crest[1]-4.025,crest[2]),(plug_x,bend_y+3.52,far),(plug_x,bend_y,far)],
        [(plug_x,bend_y,far),(plug_x,bend_y-u,far),(plug_x,bend_y-R,plug_z+R+u),(plug_x,bend_y-R,plug_z+R)],
        [(plug_x,bend_y-R,plug_z+R),(plug_x,bend_y-R,plug_z+R-u),(plug_x,bend_y-u,plug_z),(plug_x,bend_y,plug_z)]]
    edges=[]
    for pts in ctrl:
        curve=Part.BezierCurve();curve.setPoles([V(*v) for v in pts]);edges.append(curve.toShape())
    path=Part.Wire(edges)
    if path_only: return path
    disk=Part.Wire([Part.makeCircle(bat['wire_radius'],V(*a),V(1,0,0))])
    return path.makePipeShell([disk],True,False),path
battery_lead,battery_path=lead_shape(0,bat['route_slack'])
batt_hw=dict(Pouch=cell,PCMWrap=wrap,ProtectionPCB=protection,FloorLiner=liner,
             LiftSling=ribbon,BatteryPlug=housing,BatteryLead=battery_lead)
if optional_end_spacer:
    # Optional insulated end pad opposite the protection board and wiring.
    # The keeper overlaps its ends so it can be removed when the cover is off.
    batt_hw['BatteryEndSpacer']=rr(cx-cw/2-.3,tray_y-.45,cell_z,cw+.6,
                                   optional_end_spacer,ct+.25,1.35)

for bx,by in batposts:
    boss=cyl(bx,by,1.9,3.05,cz-1.9)
    collar=cyl(bx,by,cz-.15,2.1,.95)
    front=fuse([front,boss,collar]).cut(cyl(bx,by,cz-6.4,.84,7.5))
# Reuse the battery pillar as an edge stop. No freestanding blade.
post_x,post_y=batposts[1]
wall_x=xl-pcb['left_datum']
stop_root=post_x+1.6
stop_z=bz-1.4
side_stop=xz_profile([(stop_root,stop_z-(wall_x-stop_root)-.6),
                      (wall_x,stop_z),(wall_x,bz+1.2),(stop_root,bz+1.2)],
                     post_y-1.3,2.6)
# Wider datum on the opposite unloaded edge. Existing post carries the
# bearing, and a second floor-rooted rib catches the corner next to the mic.
reg=pcb['register_low']
datum_side=xz_profile([(wall_x-2.25,1.95),(wall_x-.52,1.95),
   (wall_x-.52,bz-.84),(wall_x,bz-.32),(wall_x,bz+1.2),
   (wall_x-.5,bz+1.8),(wall_x-2.25,bz+1.8)],reg,pcb['register_high']-reg)
front=fuse([front,side_stop,datum_side]).removeSplitter()
ear_mount=sp['a_ear_mount']

# The speaker lead drops behind the magnet, then rolls through the vacant
# strip below the three connectors. The bottom tangent moves by half the
# connector withdrawal, so both plug positions use the same cut length.
def speaker_wire(start,stroke=0):
    z=plug_z
    left_x=start[0] if start[0]<-18.5 else -21
    radius=5
    low=15.8-stroke/2
    mid=V(left_x,30,z)
    curve=Part.BezierCurve()
    if start[2]<9:
        curve.setPoles([V(*start),V(-18.4,30,10.4),V(-21.1,31.8,15),V(left_x,36,z),mid])
    else:
        curve.setPoles([V(*start),V(left_x,start[1]+1,start[2]+5),V(left_x,38,z),mid])
    root=V(left_x,low+radius,z)
    turn1=V(left_x+radius,low,z)
    turn2=V(speaker_x-radius,low,z)
    tangent=V(speaker_x,low+radius,z)
    end=V(speaker_x,plug_y-stroke+.15,z)
    diag=radius/math.sqrt(2)
    arc1=Part.Arc(root,V(left_x+radius-diag,low+radius-diag,z),turn1)
    arc2=Part.Arc(turn2,V(speaker_x-radius+diag,low+radius-diag,z),tangent)
    edges=[curve.toShape(),Part.makeLine(mid,root),arc1.toShape(),
           Part.makeLine(turn1,turn2),arc2.toShape(),Part.makeLine(tangent,end)]
    path=Part.Wire(edges)
    disk=Part.Wire([Part.makeCircle(.80,V(*start),curve.tangent(0)[0])])
    lead=path.makePipeShell([disk],True,False)
    assert lead.isValid()
    return lead,path

bridge_z=seat+ear_mount['lift']
def audio_origin():
    return (-sp['A3413'][0]/2-.55,sy+3.7,bridge_z-sp['A3413'][2]+1.15)
def a3413_mount(extra=0):
    width,height,depth=sp['A3413']
    thickness=ear_mount['bridge_thickness']
    # Photo 2: speaker lies between the grille and elevated beam.
    face=bridge_z
    frame=rr(-19,sy-6.5,face,38,13,thickness,3)
    wings=stadium((-mount,sy),(mount,sy),3.4,face,thickness)
    bridge=fuse([frame,wings]+[cyl(x,sy,seat,3.4,face-seat+.25) for x in (-mount,mount)])
    window=rr(-12,sy-5.1,face-.1,24,10.2,thickness+.2,1.4)
    cuts=[window,box(-22,sy+2.12,face-.1,4.1,6,thickness+.2)]
    for x in (-mount,mount):
        # Print top face down. A two-course bridge supports the small through-hole
        # without creating a circular island at the seat of the screw head.
        land=seat+thickness
        headwell=cyl(x,sy,land,ear_mount['frame_recess_d']/2,face-seat+.2)
        strip=cyl(x,sy,land-.2,ear_mount['frame_recess_d']/2,.3).common(box(x-2.6,sy-1.2,land-.25,5.2,2.4,.4))
        square=box(x-1.2,sy-1.2,land-.4,2.4,2.4,.32)
        cuts.extend([cyl(x,sy,seat-.1,1.2,thickness+.2),headwell,strip,square])
    cuts.extend(cyl(x,sy,face-.1,ear_mount['pilot_d']/2,thickness+.2) for x in ear_mount['hole_centers'])
    bridge=subtract(bridge,cuts).removeSplitter()
    bottom=face-depth-extra
    speaker=rr(-width/2,sy-height/2,bottom,width,height,depth+extra,.85)
    web=ear_mount['web']
    for x in ear_mount['hole_centers']:
        end=math.copysign(width/2+1,x)
        relief=stadium((x,sy),(end,sy),ear_mount['recess_r'],bottom-.1,depth+extra-web+.1)
        speaker=speaker.cut(relief).cut(stadium((x,sy),(end,sy),ear_mount['hole_radius'],face-web-.1,web+.2))
    boot=rr(-width/2-1.2,sy+2.6,bottom+.35,2.1,2.5,2.25,.6)
    return bridge,None,{'Cavity3413':speaker,'SpeakerBoot':boot,'SpeakerLead':speaker_wire(audio_origin())[0]}

def a3413_fasteners():
    result={}
    head_z=bridge_z-ear_mount['web']
    for i,x in enumerate(ear_mount['hole_centers']):
        length=ear_mount['ear_screw_length']
        shank=ear_mount['ear_screw_diameter']/2
        screw=cyl(x,sy,head_z,shank,length)
        head=cyl(x,sy,head_z-1,ear_mount['head_d']/2,1.0)
        drive=box(x-.8,sy-.2,head_z-1.1,1.6,.40,.42)
        result[f'ScrewSpeakerEar{i}']=fuse([screw,head.cut(drive)])
    return result

def speaker_set(variant,extra=0):
    if variant=='A3413':
        return a3413_mount(extra)
    data=sp[variant]; gap=sp['radial_gap']; play=sp['axial_gap']
    base=seat; start=base+1.8; depth=data[-1]
    disk=cyl(0,sy,base,21.8,1.8)
    r=data[0]/2
    aperture=cyl(0,sy,base-.2,r-1.35,2.2)
    frame=cyl(0,sy,start,r,2).cut(cyl(0,sy,start-.1,r-1.8,2.2))
    cone=Part.makeCone(r-1.8,9.1,5.2,V(0,sy,start+.5))
    magnet=cyl(0,sy,start+5.7,9.1,depth-5.7+extra)
    lug=box(-r-1.9,sy+2,start+2.3,4,4,1.4)
    hw={'RigidRim':frame,'Diaphragm':cone,'Magnet':magnet,'Terminal':lug}
    ring=cyl(0,sy,base+1.5,r+gap+1.35,4.8).cut(cyl(0,sy,base+1.3,r+gap,5.5))
    ring=ring.cut(box(-r-3,sy+1,base+1,6,8,9))
    rails=[ring]
    for side in [-1,1]:
        rails.append(box(-3,sy+((r-1.25) if side>0 else -(r+gap+1)),start+2+play,6,2.65,1.5))
    wire_start=(-r-1.1,sy+4,start+3.2)
    # Driver drops into its seat from the rear; a removable bridge captures it.
    # Retainers are a separate bridge installed after seating, sharing both screws.
    body=fuse([disk.cut(aperture)]+[cyl(x,sy,base,3.7,1.8) for x in [-mount,mount]]+[box(-mount,sy-2.25,base,2*mount,4.5,1.8).cut(aperture)]+rails)
    body=subtract(body,[cyl(x,sy,base-.3,sp['hole_r'],3.1) for x in [-mount,mount]])
    # Split at the retention height; removable back strap seated on towers.
    cutz=start+2+play
    body=body.common(box(-40,-2,base-.2,80,76,cutz-base+.2)).removeSplitter()
    for x in [-mount,mount]:
        tower=cyl(x,sy,base,3.0,cutz-base).cut(cyl(x,sy,base-.1,1.2,cutz-base+.3))
        body=fuse([body,tower])
    # The bridge follows the rigid circular frame, clear of diaphragm and magnet.
    strap=cyl(0,sy,cutz,data[0]/2+1.6,1.8).cut(cyl(0,sy,cutz-.2,data[0]/2-1.2,2.2))
    tabs=[box(x if x<0 else data[0]/2-.6,sy-2.6,cutz,(mount-data[0]/2)+1.1,5.2,1.8) for x in [-mount,mount]]
    strap=fuse([strap]+tabs+[cyl(x,sy,cutz,3,1.8) for x in [-mount,mount]])
    strap=strap.cut(box(-data[0]/2-2.1,sy+1,cutz-.1,4.8,7,2.2))
    strap=subtract(strap,[cyl(x,sy,cutz-.2,1.2,2.3) for x in [-mount,mount]])
    hw['SpeakerLead']=speaker_wire(wire_start)[0]
    return body,strap,hw

def board_set(wid=bw,hei=bh):
    board=box(sx-wid/2,yb,bz,wid,hei,pcb['t'])
    board=subtract(board,[cyl(x,y,bz-.2,pcb['hole_r'],2.4) for x,y in hx])
    # The reverse face in frame 12s has a row of four solder joints, USB
    # tabs and a flat exposed pad. Their heights share the measured stack.
    rear_z=bz+pcb['t']
    row=[cyl(sx+dx,yb+hei-4.8,rear_z,1.03,pcb['back_protrusion']) for dx in (-3.81,-1.27,1.27,3.81)]
    tabs=[box(sx+dx-.6,yb+dy-.8,rear_z,1.2,1.6,pcb['back_protrusion'])
          for dx in (-4.3,4.3) for dy in (1.3,5.0)]
    back_detail=Part.makeCompound(row+tabs+[box(sx+1,yb+17,rear_z,13,4.8,.18)])
    usb_y=yb-pcb['usb_overhang']
    out={'PCB':board,'FrontComponents':box(xl+5,yb+7,bz-front_height,bw-10,bh-14,front_height),'BackSolder':back_detail,
         'Antenna':box(xr-9,yb+bh-2.7,bz-1.25,4.4,2.1,1.25),'Mic':box(mx-1,mi_y-.8,bz-mic['package_height'],2,1.6,mic['package_height']),
         'USBsocket':box(sx-pcb['usb_w']/2,usb_y,bz-front_height,pcb['usb_w'],9.8,front_height),
         'BatterySocket':board_socket(plug_x),'SpeakerSocket':board_socket(speaker_x),
         'SpeakerPlug':mated_plug(speaker_x),
         'InterruptSwitch':fuse([box(xr-2,ky-2,kz-1.25,2.22,4,2.5),box(xr+.2,ky-pcb['key_height']/2,kz-.74,pcb['key_projection']-.2,pcb['key_height'],1.48)]),'PowerBase':box(xr-2,py-2.6,kz-1.25,2+power['base_stickout'],5.2,2.5),
         'PowerSwitch':box(xr+power['base_stickout'],tip_center_y-tip_width/2,kz-power['lug_z']/2,power['projection']-power['base_stickout'],tip_width,power['lug_z'])}
    out['USBsocket']=out['USBsocket'].cut(box(sx-4.25,usb_y-.1,bz-front_height/2-1.32,8.5,6.1,2.64))
    return out
uz=bz-front_height/2
male_y=yb-pcb['usb_overhang']
reach=usb['male_reach']
pw_tip,pt_tip=usb['plug']
bw_tip,bt_tip,tail_len=usb['male_boot']
mw,mh=usb['port']
inner_male=box(sx-pw_tip/2,male_y,uz-pt_tip/2,pw_tip,reach,pt_tip)
male_boot=box(sx-bw_tip/2,male_y-tail_len,uz-bt_tip/2,bw_tip,tail_len,bt_tip)
flange=rr(ux-fw/2,uy-fh/2,face_z,fw,fh,usb['panel_depth'],.5)
flange=subtract(flange,[cyl(x,y,face_z-.2,usb['diameter']/2,3) for x,y in panel_axes])
panel=fuse([flange,box(ux-5.05,uy-2.05,D-8.4,10.1,4.1,6.3)])
panel=panel.cut(box(ux-mw/2,uy-mh/2,D-6,mw,mh,7))
# Solder lands and insulation with a lateral wire exit.
wire_z=uz+2*usb['bend']
tail=box(ux-5.1,uy-2.15,wire_z-1.65,10.2,4.3,D-8.4-wire_z+1.65)
panel_hw={'PanelSocket':panel,'PanelTail':tail}
for i,(x,y) in enumerate(panel_axes):
    post=cyl(x,y,D-6,.98,6)
    cap=cyl(x,y,D,1.85,1.35).cut(box(x-1.2,y-.22,D+.93,2.4,.44,.6))
    panel_hw['ScrewPanel'+str(i)]=fuse([post,cap])
male_hw={'BoardMale':inner_male,'MaleBoot':male_boot}

def service_loop(opening=0,unplug=0):
    # Constant length: the return leg takes up half the net endpoint motion.
    lower=usb['initial_y']
    returning=usb['return_y']
    a=male_y-tail_len-unplug
    turn=usb['loop_x']+(opening-unplug)/2
    R=usb['bend']
    Z=wire_z+opening
    e=[]
    def straight(p,q):
        if math.dist(p,q)>1e-6:e.append(Part.makeLine(V(*p),V(*q)))
    def arc(p,m,q):
        e.append(Part.Arc(V(*p),V(*m),V(*q)).toShape())
    s=math.sqrt(.5)
    straight((sx,a,uz),(sx,lower+4,uz))
    arc((sx,lower+4,uz),(sx-4+4*s,lower+4-4*s,uz),(sx-4,lower,uz))
    # Two tangent arcs lift the cable above the lower locating lip.
    dy=(returning-lower)/2
    dx=4
    angle=2*math.atan2(dy,dx)
    rad=(dx*dx+dy*dy)/(2*dy)
    xm=sx-4
    half_x=rad*math.sin(angle/2)
    half_y=rad*(1-math.cos(angle/2))
    arc((xm,lower,uz),(xm-half_x,lower+half_y,uz),(xm-dx,lower+dy,uz))
    arc((xm-dx,lower+dy,uz),(xm-2*dx+half_x,returning-half_y,uz),(xm-2*dx,returning,uz))
    lower=returning
    straight((xm-2*dx,lower,uz),(turn,lower,uz))
    arc((turn,lower,uz),(turn-R*s,lower,uz+R-R*s),(turn-R,lower,uz+R))
    straight((turn-R,lower,uz+R),(turn-R,lower,Z-R))
    arc((turn-R,lower,Z-R),(turn-R*s,lower,Z-R+R*s),(turn,lower,Z))
    straight((turn,lower,Z),(0,lower,Z))
    root=(ux-5,uy-1.0,Z)
    tip=Part.BezierCurve()
    tip.setPoles([V(0,lower,Z),V(3,lower,Z),V(root[0]-3,root[1],Z),V(*root)])
    e.append(tip.toShape())
    path=Part.Wire(e)
    disk=Part.Wire([Part.makeCircle(usb['wire_radius'],V(sx,a,uz),V(0,-1,0))])
    wire=path.makePipeShell([disk],True,False)
    assert wire.isValid()
    return wire,path

loop_body,loop_path=service_loop()
extension={**male_hw,**panel_hw,'UsbLoop':loop_body}
grip_w,grip_h,grip_len=usb['outer_grip']
plug={'PlugShell':box(ux-pw_tip/2,uy-pt_tip/2,D-reach,pw_tip,pt_tip,reach),
      'PlugGrip':rr(ux-grip_w/2,uy-grip_h/2,D,grip_w,grip_h,grip_len,.85),
      'StrainRelief':cyl(ux,uy,D+grip_len,2.15,4),
      'PowerCable':cyl(ux,uy,D+grip_len+4,1.65,10)}
def print_pose(name,s):
    a=s.copy()
    if name in ('Rear','BatteryKeeper','SeatA3413'): a.rotate(V(),V(0,1,0),180)
    if name=='SideKey': a.rotate(V(),V(0,1,0),-90)
    b=mesh(a).BoundBox; a.translate(V(-b.Center.x,-b.Center.y,-b.ZMin))
    return a
def mesh(s):
    # Separate tessellation for the lid. Avoid nearly collinear triangles in the rounded k.
    b=s.BoundBox
    if 69.99<b.YLength<70.1 and 20.5<b.ZLength<21.2:
        return MeshPart.meshFromShape(Shape=s.copy(False,False),LinearDeflection=.045,AngularDeflection=.19,Relative=False)
    return MeshPart.meshFromShape(Shape=s,LinearDeflection=.065,AngularDeflection=.16,Relative=False)
def itvol(a,b):
    if not a.BoundBox.intersect(b.BoundBox): return 0.
    return max(0,a.common(b).Volume)
def save_record(name,data):
    (ROOT/'evidence'/f'{name}.json').write_text(json.dumps(data,ensure_ascii=False,indent=2))
def doc_export(v,all_shapes):
    doc=F.newDocument(v)
    for name,s in all_shapes.items():
        o=doc.addObject('Part::Feature',name);o.Label=name;o.Shape=exchange_x(s)
    doc.recompute();doc.saveAs(str(ROOT/'assembly'/f'{v}.FCStd'))
    Part.export(doc.Objects,str(ROOT/'assembly'/f'{v}.step'));F.closeDocument(doc.Name)
def retainer_name(variant):
    return 'SeatA3413' if variant=='A3413' else 'Clamp'+variant

def run():
    solids={'Front':front,'Rear':back,'SideKey':button,'PowerSlider':slider,'BatteryWell':well,'BatteryKeeper':cover}
    board=board_set(); datasets={}
    for variant in ['A3413','B40','B36']:
        carrier,retainer,driver=speaker_set(variant)
        solids['Seat'+variant]=carrier
        if retainer is not None:
            solids[retainer_name(variant)]=retainer
        datasets[variant]={**{k:solids[k] for k in ('Front','Rear','SideKey','PowerSlider','Seat'+variant,retainer_name(variant))},**board,**driver,**plug,**extension,'BatteryWell':well,'BatteryKeeper':cover,**batt_hw}
    solids['PowerSlider']=print_slider  # print centered, place at the alignment shift in assemblies
    solids['Rear']=rear_free  # print the undeflected cover, assembly retains preload
    geom={}
    for name,s in solids.items():
        b=s.BoundBox
        geom[name]={'valid':s.isValid(),'solids':len(s.Solids),'volume':s.Volume,'bbox':[b.XLength,b.YLength,b.ZLength]}
        print('PART',name,geom[name],flush=True)
        if name != "PowerSlider":
            s=exchange_x(s)
        s.exportStep(str(ROOT/'step'/f'{name}.step'))
        m=mesh(print_pose(name,s));m.write(str(ROOT/'stl'/f'{name}.stl'))
        mb=mesh(s).BoundBox; geom[name]['bbox']=[mb.XLength,mb.YLength,mb.ZLength]
        geom[name].update(mesh_solid=m.isSolid(),mesh_components=m.countComponents(),mesh_self_intersection=m.hasSelfIntersections())
    save_record('geometry',geom)
    # Named unshifted assembly meshes used for all renderings, from these OCC solids only.
    cache=ROOT/'assembly'/'display';cache.mkdir(exist_ok=True)
    for key,s in [('Front',front),('Rear',back)]:
        mesh(exchange_x(s.common(box(-56,-8,-10,56+sx,100,78)))).write(str(cache/f'{key}Section.stl'))
    for variant,shapes in datasets.items():
        fasteners={}
        for group,holes,top,length in [('Battery',batposts,ear_top,bat['screw_length']),('Keeper',keepposts,outer_top,bat['screw_length']),('Lid',posts,seam+3,8),('Pcb',hx,bz+pcb['t']+screw['board_washer_t'],screw['board_length']),('Driver',[(-mount,sy),(mount,sy)],(seat+ear_mount['bridge_thickness'] if variant=='A3413' else shapes[retainer_name(variant)].BoundBox.ZMax),ear_mount['common_screw_length'] if variant=='A3413' else 10)]:
            for i,(x,y) in enumerate(holes):
                shaft,head=(screw['board_shank']/2,screw['board_head']/2) if group=='Pcb' else (.99,1.95)
                blank=fuse([cyl(x,y,top-length,shaft,length),cyl(x,y,top,head,1.45)])
                drive=fuse([box(x-1.15,y-.30,top+.85,2.3,.6,1),box(x-.30,y-1.15,top+.85,.6,2.3,1)])
                fasteners[f'Screw{group}{i}']=blank.cut(drive)
        for i,(x,y) in enumerate(hx):
            fasteners['InsulatingWasher'+str(i)]=cyl(x,y,bz+pcb['t'],screw['board_washer_od']/2,screw['board_washer_t']).cut(cyl(x,y,bz+pcb['t']-.1,screw['board_washer_id']/2,screw['board_washer_t']+.2))
        shapes=shapes|fasteners
        if variant=='A3413': shapes.update(a3413_fasteners())
        doc_export(variant,shapes)
        for key,s in shapes.items():
            label=key+variant if key.startswith('ScrewDriver') or key in ('SpeakerLead','RigidRim','Diaphragm','Terminal') else key
            path=cache/f'{label}.stl'
            mesh(exchange_x(s)).write(str(path))
        (cache/f'{variant}.json').write_text(json.dumps({k:(k+variant if k.startswith('ScrewDriver') or k in ('SpeakerLead','RigidRim','Diaphragm','Terminal') else k) for k in shapes}))
    check(datasets)
def check(datasets):
    from itertools import combinations
    out={}
    def compare(fixed,moving):
        return {a+'/'+b:round(v,4) for a,s in fixed.items() for b,targ in moving.items() if (v:=itvol(s,targ))>.002}
    for variant,shapes in datasets.items():
        fixed={k:shapes[k] for k in ('Front','Rear','SideKey','PowerSlider','Seat'+variant,retainer_name(variant))}
        hw={k:v for k,v in shapes.items() if k not in fixed}
        overlaps=compare(fixed,hw)
        # Thread engagement is checked independently in screw_access.
        for i in range(2):
            overlaps.pop('Rear/ScrewPanel'+str(i),None)
        for (a,s),(b,targ) in combinations(fixed.items(),2):
            vol=itvol(s,targ)
            if vol>.002:overlaps[a+'/'+b]=round(vol,4)
        board=board_set()
        tests={}
        # Sample translation at <=1 mm and record the first positive volume.
        def travel(label,group,blockers,delta):
            result={}
            for n,s in group.items():
                for target,targ in blockers.items():
                    # Position samples plus midpoints. Report method explicitly.
                    count=max(3,math.ceil(max(map(abs,delta))/1.0))
                    for i in range(count+1):
                        f=i/count
                        v=itvol(shifted(s,*[d*f for d in delta]),targ)
                        if v>.002: result[n+'/'+target]=[f,round(v,3)];break
            tests[label]=result
        seatname='Seat'+variant;clampname=retainer_name(variant)
        travel('pcb_from_rear',board,{'Front':front,seatname:fixed[seatname],clampname:fixed[clampname],'Key':button,'Slider':slider},(0,0,42))
        travel('seat_from_rear',{seatname:fixed[seatname]},{'Front':front},(0,0,40))
        driver={k:v for k,v in hw.items() if k not in board and k not in plug and k not in extension and k not in batt_hw and k not in ('BatteryWell','BatteryKeeper','SpeakerLead')}
        if variant=='A3413':
            # A screws installed outside first. Drop the complete module and its exit lead.
            travel('module_from_rear',driver|{seatname:fixed[seatname],'SpeakerLead':hw['SpeakerLead'],**a3413_fasteners()},{'Front':front},(0,0,38))
        else:travel('driver_from_rear',driver,{'Front':front,seatname:fixed[seatname]},(0,0,38))
        if variant!='A3413':
            travel('clamp_from_rear',{clampname:fixed[clampname]},driver|{'Front':front,seatname:fixed[seatname]},(0,0,38))
        travel('rear_closure',{'Rear':back,**panel_hw},{k:v for k,v in shapes.items() if k not in plug and k not in panel_hw and k not in ('Rear','UsbLoop')},(0,0,32))
        travel('key_slide_from_rear',{'SideKey':button},{'Front':front},(0,0,42))

        travel('key_stroke',{'SideKey':button},{'Front':front,'RearRigid':rigid_back},(-key['travel'],0,0))
        travel('slider_from_rear',{'slider':shifted(slider,-power['load_shift'],0,0)},{'Front':front,'Key':button},(0,0,43))

        travel('USB_insert_grip',plug,{'Front':front,'Rear':back,**panel_hw},(0,0,20))
        travel('speaker_plug_before_seating',{'plug':board['SpeakerPlug']},{k:v for k,v in board.items() if k not in ('SpeakerPlug','SpeakerSocket')},(0,-7,0))
        travel('power_slide_envelope',{'switch':board['PowerSwitch']},{'Front':front,'Rear':back},(0,power['throw']/2,0))
        travel('power_slide_reverse',{'switch':board['PowerSwitch']},{'Front':front,'Rear':back},(0,-power['throw']/2,0))
        travel('routed_wire_rear_closure',{'Rear':back},{'wire':hw['SpeakerLead']},(0,0,32))
        tools={}
        for label,pt,z in [('PCB',p,bz+pcb['t']) for p in hx]+[('carrier',(x,sy),seat+ear_mount['bridge_thickness'] if variant=='A3413' else fixed[clampname].BoundBox.ZMax) for x in [-mount,mount]]+[('lid',p,seam+3) for p in posts]:
            bit=cyl(*pt,z+.1,1.95,48)
            blockers={'Front':front,'Rear':back} if label=='lid' else {'Front':front,seatname:fixed[seatname],clampname:fixed[clampname]}
            tools[str((label,pt))]=compare(blockers,{'bit':bit})
        sens={}
        for nm,larger in [('PCB_W+2',board_set(bw+2,bh)['PCB']),('PCB_H+2',board_set(bw,bh+2)['PCB'])]:
            sens[nm]=compare(fixed,{nm:larger})
        larger=speaker_set(variant,2)[2]
        sens['Depth+2']=compare(fixed,{k:v for k,v in larger.items() if k in ['Cavity3413','Magnet']})
        grille_block=sum(itvol(cyl(x,y,2.4,P['hole_radius'],seat+1.79-2.4),fixed[seatname]) for x,y in hole_xy)/(1.79*len(hole_xy)*math.pi*P['hole_radius']**2)
        dist={n:round(a.distToShape(b)[0],3) for n,a,b in [('PCB_rear',board['PCB'],back),('speaker_to_PCB',hw.get('Magnet',hw.get('Cavity3413')),board['PCB']),('plug_grip_to_screw',plug['PlugGrip'],panel_hw['ScrewPanel0']),('key_tip_switch',pin,board['InterruptSwitch'])]}
        out[variant]=dict(unexpected_overlap_mm3=overlaps,paths_sampled=tests,tools=tools,sensitivity=sens,clearance_mm=dist,holes=len(hole_xy),area_mm2=len(hole_xy)*math.pi*P['hole_radius']**2,straight_projection_blocked_fraction=grille_block,cable_above_table_mm=plug['PowerCable'].BoundBox.YMin)
        save_record('assembly_checks',out);print(variant,overlaps,tests,flush=True)
if __name__=='__main__':run()
