#!/usr/bin/env python3
"""Convert uncompressed PCD into paired Open3D and Nav2 map assets."""
import argparse
import json
import math
from pathlib import Path
import cv2
import numpy as np

from pcd import read_pcd


def fit_floor_plane(xyz):
    """Fit the floor plane near the map origin. Returns its normal, offset and fit quality."""
    sample = xyz[::max(1, (len(xyz) + 119_999) // 120_000)]
    near = sample[np.linalg.norm(sample[:, :2], axis=1) < 7]
    if len(near) < 100:
        raise ValueError('Insufficient points within 7 m of the map origin for floor fitting')
    candidates = near[near[:, 2] < np.percentile(near[:, 2], 10) + 0.55]
    if len(candidates) < 100:
        raise ValueError('Insufficient floor candidates')
    rng = np.random.default_rng(42)
    best = np.zeros(len(candidates), dtype=bool)
    for _ in range(600):
        a, b, c = candidates[rng.choice(len(candidates), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-9:
            continue
        normal /= length
        if abs(normal[2]) < 0.96:
            continue
        mask = np.abs((candidates - a) @ normal) < 0.035
        if mask.sum() > best.sum():
            best = mask
    if best.sum() < 100:
        raise ValueError('No supported floor plane')
    selected = candidates[best]
    center = selected.mean(0)
    normal = np.linalg.svd(selected - center, full_matrices=False)[2][-1]
    if normal[2] < 0:
        normal = -normal
    return {'inliers': int(best.sum()), 'normal': normal.tolist(),
            'plane_offset_m': float(-normal @ center),
            'rms_m': float(np.sqrt(np.mean(((selected - center) @ normal) ** 2)))}


def local_floor(xyz, cell=2.0):
    """Height of the floor under every point, and under the map origin.

    Over a large area the floor of a FAST-LIO map is not flat: in the 17 m maze it sags by
    17 cm from one corner to the other. One floor height for the whole map then leaves
    almost nothing of the 20 cm that separates floor from obstacle. So the floor is measured
    per 2 m square (its lowest layer of points), gaps are filled from
    the nearest square, and the heights are blended between squares."""
    x0, y0 = xyz[:, 0].min(), xyz[:, 1].min()
    columns = int((xyz[:, 0].max() - x0) / cell) + 1
    rows = int((xyz[:, 1].max() - y0) / cell) + 1
    square = ((xyz[:, 1] - y0) / cell).astype(int) * columns + ((xyz[:, 0] - x0) / cell).astype(int)
    order = np.argsort(square, kind='stable')
    keys, starts = np.unique(square[order], return_index=True)
    grid = np.full(rows * columns, np.nan, np.float32)
    for key, heights in zip(keys, np.split(xyz[order, 2], starts[1:])):
        if len(heights) >= 30:
            # Between maze panels most points are on the panels, so the floor is taken as
            # the lowest layer: the points within 6 cm of the square's lowest hundredth.
            lowest = np.percentile(heights, 1)
            grid[key] = np.median(heights[heights < lowest + .06])
    grid = grid.reshape(rows, columns)
    if np.isnan(grid).all():
        raise ValueError('No floor found for the local floor model')
    known = (~np.isnan(grid)).astype(np.uint8)
    # Every empty square takes the height of the nearest measured one.
    _, nearest = cv2.distanceTransformWithLabels(1 - known, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    values = np.zeros(nearest.max() + 1, np.float32)
    values[nearest[known > 0]] = grid[known > 0]
    grid = cv2.blur(values[nearest], (3, 3), borderType=cv2.BORDER_REPLICATE)

    def height(x, y):
        # Blend between the centres of the squares.
        gx = np.clip((np.asarray(x, np.float32) - x0) / cell - .5, 0, columns - 1)
        gy = np.clip((np.asarray(y, np.float32) - y0) / cell - .5, 0, rows - 1)
        ix, iy = np.minimum(gx.astype(int), columns - 1), np.minimum(gy.astype(int), rows - 1)
        jx, jy = np.minimum(ix + 1, columns - 1), np.minimum(iy + 1, rows - 1)
        fx, fy = gx - ix, gy - iy
        return ((grid[iy, ix] * (1 - fx) + grid[iy, jx] * fx) * (1 - fy)
                + (grid[jy, ix] * (1 - fx) + grid[jy, jx] * fx) * fy)
    return height(xyz[:, 0], xyz[:, 1]), float(height([0.], [0.])[0])


def export(source, out, resolution, known_free_radius, *, floor_band=.15,
           obstacle_min=.2, obstacle_max=1.8, max_range=None, floor_model='percentile',
           voxel_size=0.0, dilate=1, min_points=3):
    if floor_model not in ('percentile', 'plane', 'local'):
        raise ValueError('Floor model must be percentile, plane or local')
    values = (resolution, known_free_radius, floor_band, obstacle_min, obstacle_max, voxel_size)
    if not all(map(math.isfinite, values)):
        raise ValueError('Projection parameters must be finite')
    if resolution <= 0 or floor_band <= 0 or known_free_radius < 0:
        raise ValueError('Resolution and floor band must be positive, and free radius nonnegative')
    if obstacle_min >= obstacle_max:
        raise ValueError('Obstacle minimum must be below obstacle maximum')
    if voxel_size < 0:
        raise ValueError('3D voxel size must be nonnegative')
    if min_points < 1:
        raise ValueError('Minimum points per obstacle must be at least 1')
    if max_range is not None and (not math.isfinite(max_range) or max_range <= 0):
        raise ValueError('Maximum range must be finite and positive')
    xyz=read_pcd(source)
    if len(xyz)<100:raise ValueError('Map has too few finite points')
    # Range is measured in the map plane about the mapping start. Keep
    # the paired 3D localization map intact.
    projected = xyz if max_range is None else xyz[np.hypot(xyz[:, 0], xyz[:, 1]) <= max_range]
    if len(projected) < 100:
        raise ValueError('Too few points remain for occupancy projection')
    z_percentiles = dict(zip(('5', '50', '95'), map(float, np.percentile(projected[:, 2], [5, 50, 95]))))
    floor_z=z_percentiles['5']
    floor_fit = None
    if floor_model == 'plane':
        # Fit a bounded sample, then classify the full projection by signed distance.
        floor_fit = fit_floor_plane(projected)
        normal = np.asarray(floor_fit['normal'])
        floor_z = float(-floor_fit['plane_offset_m'] / normal[2])
        above_floor = projected @ normal + floor_fit['plane_offset_m']
    elif floor_model == 'local':
        # floor_z becomes the floor where mapping began: that is where navigation starts
        # counting heights from.
        floor_under, floor_z = local_floor(projected)
        above_floor = projected[:, 2] - floor_under
    else:
        above_floor = projected[:, 2] - floor_z
    ox=float(np.floor((projected[:,0].min()-.5)/resolution)*resolution)
    oy=float(np.floor((projected[:,1].min()-.5)/resolution)*resolution)
    width=int(np.ceil((projected[:,0].max()+.5-ox)/resolution))
    height=int(np.ceil((projected[:,1].max()+.5-oy)/resolution))
    if width*height>8_000_000:raise ValueError('Projected occupancy map is too large')
    ix=np.floor((projected[:,0]-ox)/resolution).astype(int)
    iy=np.floor((projected[:,1]-oy)/resolution).astype(int)
    floor=np.zeros((height,width),np.uint8)
    obstacle=np.zeros_like(floor)
    floor_mask=np.abs(above_floor)<floor_band
    obstacle_band=(above_floor>obstacle_min)&(above_floor<obstacle_max)
    floor[iy[floor_mask],ix[floor_mask]]=1
    obstacle[iy[obstacle_band],ix[obstacle_band]]=1
    # A walked map carries a few dozen stray points in mid-air, one at a time, and each one
    # would become an obstacle cell in open floor. A real object is hit again and again
    # (tens of points a cell), so a group of touching cells resting on fewer than
    # min_points points in all is dropped.
    support=np.zeros((height,width),np.int64)
    np.add.at(support,(iy[obstacle_band],ix[obstacle_band]),1)
    groups,labels=cv2.connectedComponents(obstacle,connectivity=8)
    weak=np.bincount(labels.ravel(),weights=support.ravel(),minlength=groups)<min_points
    weak[0]=False                                   # label 0 is the background
    stray_cells=int(weak[labels].sum())
    obstacle[weak[labels]]=0
    cover=cv2.dilate(floor,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(int(.8/resolution)//2*2+1,)*2))
    if known_free_radius>0:
        cx=int((0.-ox)/resolution);cy=int((0.-oy)/resolution)
        cv2.circle(cover,(cx,cy),round(known_free_radius/resolution),1,-1)
    # Scans leave gaps in thin walls; growing obstacles by one cell closes them.
    occupied=cv2.dilate(obstacle,np.ones((2*dilate+1,)*2,np.uint8)) if dilate else obstacle
    image=np.full((height,width),205,np.uint8)
    image[cover>0]=254
    image[occupied>0]=0
    origin_x = math.floor(-ox / resolution)
    origin_y = math.floor(-oy / resolution)
    origin_cell = int(image[origin_y, origin_x]) if 0 <= origin_x < width and 0 <= origin_y < height else None
    source_points = len(xyz)
    if voxel_size:
        cells = np.floor(xyz / voxel_size).astype(np.int64)
        _, inverse, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
        inverse = inverse.reshape(-1)
        xyz = np.column_stack([np.bincount(inverse, weights=axis) / counts for axis in xyz.T])
        if len(xyz) < 100:
            raise ValueError('Too few points after 3D downsampling; reduce --voxel')
    out.mkdir(parents=True,exist_ok=True)
    ply=out/'map.ply'
    with ply.open('w') as f:
        f.write(f'ply\nformat ascii 1.0\nelement vertex {len(xyz)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n')
        np.savetxt(f,xyz,fmt='%.4f')
    with (out/'map.pgm').open('wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode());f.write(image[::-1].tobytes())
    (out/'map.yaml').write_text(f'image: map.pgm\nmode: trinary\nresolution: {resolution}\n'
                                f'origin: [{ox}, {oy}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    # start_pose: where the robot stood when mapping began, as x y z roll pitch yaw (m, degrees)
    # in the map. Navigation starts from this pose instead of searching the map for the robot,
    # so the robot has to be put back there. In a maze every corner looks like the others and
    # a search cannot tell them apart.
    meta={'source_pcd':str(source.resolve()),'frame':'camera_init','map_from_camera_init':[0,0,0,0,0,0],
          'start_pose':[0.,0.,0.,0.,0.,0.],
          'points':len(xyz),'source_points':source_points,'voxel_size_m':voxel_size,
          'floor_z':floor_z,'resolution':resolution,'origin':[ox,oy,0],
          'size':[width,height],'known_free_radius':known_free_radius,
          'projected_points': len(projected), 'max_range': max_range,
          'z_percentiles': z_percentiles, 'floor_band': floor_band,
          'obstacle_min': obstacle_min, 'obstacle_max': obstacle_max,
          'origin_cell': origin_cell,
          'min_points': min_points, 'stray_cells_removed': stray_cells,
          'free_cells':int((image==254).sum()),
          'occupied_cells':int((image==0).sum()),'unknown_cells':int((image==205).sum())}
    if floor_fit is not None:
        meta.update(floor_model=floor_model, floor_fit=floor_fit)
    if floor_model == 'local':
        meta.update(floor_model=floor_model, floor_range=[float(floor_under.min()), float(floor_under.max())])
    (out/'metadata.json').write_text(json.dumps(meta,indent=2))
    print(json.dumps(meta,indent=2))

def main():
    p=argparse.ArgumentParser();p.add_argument('pcd',type=Path);p.add_argument('--out',type=Path,default=Path('sim/generated/mapping'))
    p.add_argument('--resolution',type=float,default=.1)
    p.add_argument('--voxel', type=float, default=0., help='3D PLY voxel size in metres, independent of 2D projection')
    p.add_argument('--known-free-radius',type=float,default=1.5,
                   help='Verified clear radius around initial camera_init origin; obstacles still take precedence')
    p.add_argument('--floor-band', type=float, default=.15, help='Ground band half-width in metres')
    p.add_argument('--obstacle-min', type=float, default=.2, help='Minimum obstacle height above estimated ground')
    p.add_argument('--obstacle-max', type=float, default=1.8, help='Maximum obstacle height above estimated ground')
    p.add_argument('--max-range', type=float, help='Limit 2D projection to this radius in metres around the mapping start')
    p.add_argument('--floor-model', choices=('percentile', 'plane', 'local'), default='percentile',
                   help='plane for a tilted, flat indoor floor; local measures the floor per 2 m square, '
                        'for large maps whose floor comes out bent')
    p.add_argument('--dilate', type=int, default=1,
                   help='Cells to grow obstacles by; 0 keeps walls at their measured thickness')
    p.add_argument('--min-points', type=int, default=3,
                   help='Obstacle cells that touch and rest on fewer points than this in all are dropped; 1 keeps everything')
    args=p.parse_args()
    try:
        export(args.pcd, args.out, args.resolution, args.known_free_radius,
               floor_band=args.floor_band, obstacle_min=args.obstacle_min,
               obstacle_max=args.obstacle_max, max_range=args.max_range,
               floor_model=args.floor_model, voxel_size=args.voxel, dilate=args.dilate,
               min_points=args.min_points)
    except (ValueError, OSError, KeyError) as error:
        p.error(str(error))
if __name__=='__main__':main()
