"""Monocular upright-box fitting using public dimensions and calibrated axes."""
import itertools
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def locate_book(rgb):
    r,g,b = (rgb[:,:,i].astype(np.float32) for i in range(3))
    mask = ((r > 70) & (r > 1.5*g) & (r > 1.5*b)).astype(np.uint8)
    count, labels, stats, centers = cv2.connectedComponentsWithStats(mask, 8)
    if count < 2:
        raise ValueError('No red target component in the image')
    index = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    x,y,w,h,area = map(int, stats[index])
    if area < 150:
        raise ValueError('Target component is too small')
    return [x,y,x+w-1,y+h-1], area


def fit_box(bbox, intrinsics, calibration, dimensions=(0.08,0.05,0.30)):
    k = intrinsics['camera_matrix']
    fx,fy,cx,cy = (float(k[n]) for n in ('fx','fy','cx','cy'))
    # The observed book starts upright with world-aligned edges. Rotation
    # transforms the known edge directions; translation is solved from pixels.
    optical_to_world = Rotation.from_quat(calibration['rotation_xyzw'])
    corners = np.array(list(itertools.product(*[[-d/2,d/2] for d in dimensions])))
    relative = optical_to_world.inv().apply(corners)
    def project(center):
        p = relative + center
        if np.min(p[:,2]) <= 0.02:
            return np.ones(4)*1e5
        uv = p[:,:2]/p[:,2:3]*[fx,fy]+[cx,cy]
        return np.r_[uv.min(axis=0),uv.max(axis=0)]
    target = np.array(bbox, dtype=float) + [-0.5,-0.5,0.5,0.5]
    z = dimensions[2]*fy/max(1,bbox[3]-bbox[1]+1)
    u,v = (bbox[0]+bbox[2])/2, (bbox[1]+bbox[3])/2
    guess = np.array([(u-cx)*z/fx,(v-cy)*z/fy,z])
    fit = least_squares(lambda x:project(x)-target, guess, bounds=([-5,-5,0.2],[5,5,5]), max_nfev=300, xtol=1e-12, ftol=1e-12, gtol=1e-12)
    residual = project(fit.x)-target
    rms = float(np.sqrt(np.mean(residual**2)))
    if not fit.success or rms > 2.0:
        raise ValueError(f'Image/model reprojection mismatch: {rms:.3f} px')
    return fit.x.tolist(), {'method':'upright_box_pinhole_fit', 'reprojection_rms_px':rms,
        'projected_bbox_px':project(fit.x).tolist(), 'observed_bbox_edges_px':target.tolist(),
        'dimensions_m':list(dimensions), 'assumption':'initial book edges aligned with world axes'}
