"""Measure the reference topology in a fresh metric LiDAR grid."""
import math

import cv2
import numpy as np

from survey_geometry import Alignment, rotation


def opposite_faces(points, resolution):
    """Return two measured inner faces per axis, rejecting isolated extreme hits."""
    limits = np.percentile(points, [1, 99], axis=0)
    spans = limits[1] - limits[0]
    for axis in range(2):
        lateral = 1-axis
        for side in range(2):
            support = points[np.abs(points[:,axis]-limits[side,axis]) < 1.8*resolution]
            occupied_bins = np.unique(np.floor(support[:,lateral] / .14))
            if len(occupied_bins) * .14 < max(.55, .18*spans[lateral]):
                return None
            limits[side,axis] = np.median(support[:,axis])
    return limits


def sample(field, cells):
    x,y = cells.T
    inside = (x>=0)&(y>=0)&(x<field.shape[1])&(y<field.shape[0])
    values = np.zeros(len(cells))
    values[inside] = field[y[inside],x[inside]]
    return values


def verify_alignment(floor, grid, fit):
    """Retain an established room frame only if this grid independently supports it."""
    distance = cv2.distanceTransform((~grid.wall).astype("uint8"),cv2.DIST_L2,5)*grid.res
    centre = (floor.inner_lo+floor.inner_hi)/2
    span = floor.inner_hi-floor.inner_lo
    def wall_support(points, tolerance):
        cells = grid.cells(fit.to_map(points))
        return sample(distance<tolerance,cells).mean()

    perimeter,dividers = [],[]
    for name,rect in floor.wall_bounds.items():
        outer = name.startswith("perimeter_")
        if not outer and "_divider_" not in name:
            continue
        lo,hi = rect[:2],rect[2:]
        normal = np.argmin(hi-lo)
        points = np.linspace(lo,hi,24)[2:-2]
        middle = (lo[normal]+hi[normal])/2
        if outer:
            points[:,normal] = (floor.inner_lo if middle<centre[normal] else floor.inner_hi)[normal]
            perimeter.append(wall_support(points,.10))
        else:
            points[:,normal] = middle
            half_thickness = .5*(hi[normal]-lo[normal])*fit.scale[normal]
            dividers.append(wall_support(points,half_thickness+.095))
    if (len(perimeter)!=4 or len(dividers)!=4 or min(perimeter)<.60 or np.mean(perimeter)<.76
            or min(dividers)<.70 or np.mean(dividers)<.85):
        return False

    # A repeated bay in a different orientation must not determine the room IDs.
    anchor = (np.linspace(*floor.anchor.reshape(2,2),16)-centre)/span
    votes = [wall_support(centre+(anchor@rotation(i*math.pi/2).T)*span,.09) for i in range(4)]
    if votes[0]<.80 or votes[0]-max(votes[1:])<.12:
        return False
    # Unknown or solid interiors cannot corroborate a plausible-looking outline.
    offsets = np.array([(x,y) for x in (.3,.5,.7) for y in (.3,.5,.7)])
    for rect in [floor.aisle,*floor.rooms.values()]:
        points = rect[:2]+offsets*(rect[2:]-rect[:2])
        if sample(grid.free,grid.cells(fit.to_map(points))).mean()<.55:
            return False
    return True


def measure_alignment(floor, grid):
    occupied = grid.world(np.argwhere(grid.wall)[:,::-1])
    lines = cv2.HoughLinesP(grid.wall.astype("uint8"), 1, math.pi/180, 10,
                            minLineLength=max(8,round(.40/grid.res)), maxLineGap=3)
    if len(occupied)<50 or lines is None:
        return None, "Waiting for perpendicular wall runs"
    vectors = lines[:,0,2:] - lines[:,0,:2]
    angles = np.arctan2(vectors[:,1],vectors[:,0])
    axis = np.angle(np.sum(np.linalg.norm(vectors,axis=1)*np.exp(4j*angles)))/4
    free = grid.world(np.argwhere(grid.free)[::4,::-1])
    if len(free)<30:
        return None, "Too little measured free space between walls"
    wall_distance = cv2.distanceTransform((~grid.wall).astype("uint8"),cv2.DIST_L2,5)*grid.res
    close = (wall_distance < max(.105,2.1*grid.res)).astype(float)
    anchor = np.linspace(*floor.anchor.reshape(2,2),14)
    orientations = []
    for quarter in range(4):
        candidates = []
        for delta in (-3.,-1.5,0.,1.5,3.):
            yaw = axis + quarter*math.pi/2 + math.radians(delta)
            projected = occupied @ rotation(yaw)
            limits = opposite_faces(projected,grid.res)
            if limits is None:
                continue
            low,high = limits
            scales = (high-low)/(floor.inner_hi-floor.inner_lo)
            if min(scales) <= 0:
                continue
            fit = Alignment(yaw, floor.inner_lo-low/scales, scales)
            hits = np.rint(fit.to_floor(occupied)/floor.step).astype(int)
            empty = np.rint(fit.to_floor(free)/floor.step).astype(int)
            quality = sample(floor.field,hits).mean() - sample(floor.solid,empty).mean()
            support = sample(close,grid.cells(fit.to_map(anchor))).mean()
            candidates.append((quality+.15*support,quality,support,fit))
        if candidates:
            orientations.append(max(candidates,key=lambda c:c[0]))
    orientations.sort(key=lambda c:-c[0])
    if len(orientations)<2:
        return None, "Opposite wall faces have insufficient measured span"
    score,quality,support,fit = orientations[0]
    gap = score-orientations[1][0]
    note = (f"LiDAR scale x={fit.scale[0]:.3f} y={fit.scale[1]:.3f}, "
            f"wall fit={quality:.2f}, L-wall support={support:.2f}, orientation margin={gap:.3f}")
    if quality<.72 or support<.70 or gap<.06:
        return None, note
    return fit, note


def measure_entrance(grid, fit, entrance, minimum_width=.44):
    """Locate a continuous opening bracketed by occupied walls on nearby cross sections."""
    direction, face, left, right = entrance
    normal = 0 if direction in ("east","west") else 1
    across = 1-normal
    inward = 1 if direction in ("east","north") else -1
    centre = (left+right)/2
    radius = (right-left)*fit.scale[across]/2 + .45
    spacing = grid.res/2
    offsets = np.arange(-math.ceil(radius/spacing),math.ceil(radius/spacing)+1)*spacing
    mid = len(offsets)//2
    previous = None
    for depth in np.arange(-.38, .46, grid.res):
        local = np.empty((len(offsets),2))
        local[:,normal] = face + inward*depth/fit.scale[normal]
        local[:,across] = centre + offsets/fit.scale[across]
        points = fit.to_map(local)
        cells = grid.cells(points)
        x,y = cells.T
        inside = (x>=0)&(y>=0)&(x<grid.data.shape[1])&(y<grid.data.shape[0])
        vals = np.full(len(x),-1)
        vals[inside] = grid.data[y[inside],x[inside]]
        blocked = (vals<0)|(vals>=35)
        lhs = np.flatnonzero(blocked[:mid])
        rhs = np.flatnonzero(blocked[mid:])
        if not len(lhs) or not len(rhs):
            previous = None
            continue
        i,j = lhs[-1],mid+rhs[0]
        # Require observed wall on both jambs; unknown space cannot serve as a wall.
        # RTAB can put an uncertain transition cell just in front of an occupied hit.
        wall_left = np.flatnonzero(vals[max(0,i-3):i+1]>=65)
        wall_right = np.flatnonzero(vals[j:j+4]>=65)
        if not len(wall_left) or not len(wall_right) or vals[i]<0 or vals[j]<0:
            previous = None
            continue
        i = max(0,i-3)+wall_left[-1]
        j += wall_right[0]
        width = offsets[j]-offsets[i]
        if (width<minimum_width or max(abs(local[i,across]-left),abs(local[j,across]-right))
                *fit.scale[across]>.36):
            previous = None
            continue
        if previous is not None and abs(previous-width)<.14:
            return dict(width_m=float(width),jambs_map_xy=points[[i,j]].tolist(),
                        axis=normal,inward=inward,face=float(local[mid,normal]))
        previous = width
    return None
