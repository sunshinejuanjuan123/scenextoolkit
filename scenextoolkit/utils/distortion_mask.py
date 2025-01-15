import cv2
import numpy as np
import os
import json

from scenextoolkit.scenequery.elements import Camera, Cameras, SensorFrames, IntrCalibration


def generate_dist_mask(uniscene_root):

    with open(os.path.join(uniscene_root, 'plannerGt/unisceneproto.json'), 'r') as f:
        data = json.load(f)

    cams = Cameras.from_proto_info(data['cameras'])
    os.makedirs(os.path.join(uniscene_root, 'pvbGt/masks'), exist_ok=True)

    for cam in cams.get_cameras():
        cam: Camera
        calib_file = os.path.join(uniscene_root, 'pilotGtParser/calib', '{0}/{0}-intrinsic.json'.format(cam.name))
        with open(calib_file, 'r') as f:
            calib = json.load(f).values()
        intr = IntrCalibration.from_sensetime_calib(calib)
        blank_image = np.ones((int(cam.height), int(cam.width)), dtype=np.uint8) * 255
        masked_image = cv2.undistort(
            blank_image, intr.dist_intr, intr.dist_coeffs, None, intr.undist_intr
        )
        cv2.imwrite(os.path.join(uniscene_root, 'pvbGt/masks', f'{cam.name}.png'), masked_image)
