import math
# leg footprint in local frame: x radial out from hip axis, y tangential (mm)
# A: hip servo body + small U (shaft 10mm from inner end, 30mm to outer end, +2 bracket)
# B: big U + 2nd servo (ears straddle servo 2 tangentially)
def parts(bw):
    return [[(-10,-11),(32,-11),(32,11),(-10,11)],
            [(32,-bw),(80,-bw),(80,bw),(32,bw)]]
def tf(poly,cx,cy,a):
    c,s=math.cos(a),math.sin(a)
    return [(cx+x*c-y*s, cy+x*s+y*c) for x,y in poly]
def sep(p,q):
    for P in (p,q):
        for i in range(len(P)):
            x1,y1=P[i];x2,y2=P[(i+1)%len(P)]
            nx,ny=y1-y2,x2-x1
            a=[nx*x+ny*y for x,y in p];b=[nx*x+ny*y for x,y in q]
            if max(a)<min(b) or max(b)<min(a): return True
    return False
def collide(R,swing,bw):
    a0,a1=0,math.radians(60)
    c0=(R*math.cos(a0),R*math.sin(a0)); c1=(R*math.cos(a1),R*math.sin(a1))
    for d0 in range(-swing,swing+1,1):
        for d1 in range(-swing,swing+1,1):
            for P in parts(bw):
                for Q in parts(bw):
                    if not sep(tf(P,*c0,a0+math.radians(d0)),tf(Q,*c1,a1+math.radians(d1))): return True
    return False
for bw in (28,30):
  for swing in (25,35,45):
    R=30
    while collide(R,swing,bw): R+=1
    print(f"big-U half width {bw}mm, swing ±{swing}°: min R = {R} mm")
