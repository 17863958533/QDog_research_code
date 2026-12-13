"""Prospectively fixed support geometry, obstacles, and endpoints for V6."""
import math


CELL = .20
SCENES = ('Ramp','Stairs','Corridor','Obstacles','Stacked','No-entry')
STRAIGHT_SIZE = (77, 33)
RAMP_SECTIONS = ((0,14,0,0),(14,31,0,4),(31,41,4,4),(41,59,4,8),(59,76,8,8))
STAIR_RISERS = (15,19,23,33,37,41)
CORRIDOR_GATES = ((14,20,5,15),(28,33,11,22),(42,47,15,25),(56,61,8,20))
OBSTACLE_PATCHES = ((18,9,5,5),(26,24,4,6),(34,12,5,4),(45,20,5,6),(55,7,4,5),(60,25,5,4))
SUPPORT_NOTCHES = ((27,33,29,32),(46,50,0,3),(56,62,30,32))
STACK_RAMP = (48,78,5,16,7)
STACK_LOWER = (0,48,0,35)
STACK_PLATFORM = (8,84,17,35)
STACK_SPINE = (78,84,5,35)
STACK_NOTCH = (36,42,32,35)
EXCLUSIONS = ((16,25,8,21),(32,42,15,28),(50,60,5,16),(53,57,17,19))

DEV = (((6,8),(71,23)),((7,25),(68,9)),((71,13),(7,21)))
HOLD = (((5,12),(71,18)),((8,20),(69,11)),((73,20),(6,14)),
        ((72,7),(7,22)),((10,16),(73,25)),((68,23),(9,8)))
STACK_DEV = (((6,7,0),(15,24,7)),((8,14,0),(21,23,7)),((17,25,7),(8,10,0)))
STACK_HOLD = (((5,8,0),(16,25,7)),((8,13,0),(20,21,7)),((19,27,7),(7,10,0)),
              ((22,24,7),(9,12,0)),((10,7,0),(28,27,7)),((24,26,7),(10,8,0)))


def inside(x,y,rect):
    xa,xb,ya,yb=rect
    return xa<=x<=xb and ya<=y<=yb


def ramp_level(x):
    for a,b,z0,z1 in RAMP_SECTIONS:
        if a<=x<=b:
            return z0+(x-a)*(z1-z0)/(b-a)
    raise ValueError(x)


def upper(x,y):
    return inside(x,y,STACK_SPINE) or (inside(x,y,STACK_PLATFORM) and not inside(x,y,STACK_NOTCH))


def levels(scene,x,y):
    if scene=='Stacked':
        result=set()
        if inside(x,y,STACK_LOWER):
            result.add(0)
        a,b,lo,hi,h=STACK_RAMP
        if a<=x<=b and lo<=y<=hi:
            result.add(math.floor((x-a)*h/(b-a)+.5))
        if upper(x,y):
            result.add(h)
        return result
    if scene=='Ramp':
        return (math.floor(ramp_level(x)+.5),)
    if scene=='Stairs':
        return (sum(x>=r for r in STAIR_RISERS),)
    if scene=='Obstacles' and any(inside(x,y,rect) for rect in SUPPORT_NOTCHES):
        return ()
    return (0,)


def is_hard(scene,x,y,z):
    if scene=='Ramp':
        return ((17<=x<=29 and y in (4,27)) or (34<=x<=38 and (y<=4 or y>=28))
                or (45<=x<=56 and y in (6,27)))
    if scene=='Stairs':
        return ((15<=x<=21 and y in (5,27)) or (24<=x<=30 and (y<=3 or y>=29))
                or (34<=x<=40 and y in (5,27)))
    if scene=='Corridor':
        return any(a<=x<=b and not (lo<=y<=hi) for a,b,lo,hi in CORRIDOR_GATES)
    if scene=='Obstacles':
        return any(((x-i)/a)**2+((y-j)/b)**2<=1.0 for i,j,a,b in OBSTACLE_PATCHES)
    if scene=='Stacked':
        return (z==7 and (inside(x,y,(28,34,17,18)) or inside(x,y,(51,57,32,35))
                         or inside(x,y,(61,66,17,20)))) or (z==0 and inside(x,y,(23,28,21,24)))
    if scene=='No-entry':
        return any(inside(x,y,r) for r in EXCLUSIONS)
    raise ValueError(scene)


def geometry(scene):
    nx,ny=(85,36) if scene=='Stacked' else STRAIGHT_SIZE
    support={(x,y,z) for x in range(nx) for y in range(ny) for z in levels(scene,x,y)}
    return support,{c for c in support if is_hard(scene,*c)}


def endpoint_pairs(scene,stage):
    if scene=='Stacked':
        return STACK_DEV if stage=='development' else STACK_HOLD
    return DEV if stage=='development' else HOLD
