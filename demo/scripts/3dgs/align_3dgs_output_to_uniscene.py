import os
import shutil
import json
import cv2

uniscenes_root = '/data/pvbconverter_18_3dgs'
aoutput_root = '/data/pvb18_3dgsraw'

for uniscene_name in os.listdir(uniscenes_root):
    uniscene_root = os.path.join(uniscenes_root, uniscene_name)
    print('Processing:', uniscene_root)
    if not os.path.isdir(uniscene_root):
        continue
    data_src = json.load(open(os.path.join(uniscene_root, 'data-src.json')))
    output_root = os.path.join(aoutput_root, data_src["pap_case_name"])

    os.makedirs(os.path.join(uniscene_root, 'metric/3dgs'), exist_ok=True)

    try:
        os.rename(os.path.join(output_root, 'events.out'),
                  os.path.join(uniscene_root, 'metric/3dgs',
                               "events.out.tfevents.1736440082.pt-fb218b6b35f2498ca80837dfd39f067d-worker-0.16.0"))

        shutil.copyfile(os.path.join(output_root, 'config.yml'),
                        os.path.join(uniscene_root, 'metric/3dgs', "config.yml"))
    except FileNotFoundError:
        print("No events.out or config.yml")

    cams = []
    cams_shape = []
    for cam in os.listdir(os.path.join(output_root, 'rgb')):
        cam_folder = os.path.join(output_root, 'rgb', cam)
        if not os.path.isdir(cam_folder):
            continue
        cams.append(cam)

        img = os.listdir(cam_folder)[0]
        cams_shape.append(tuple([int(i) for i in cv2.imread(os.path.join(cam_folder, img)).shape[:2]]))

    original_imgs = {cam: [] for cam in cams}
    cams_to_resize = []
    for cam in cams:
        original_cam_folder = os.path.join(uniscene_root, 'pvbGt/cameras', cam)
        for img in sorted(os.listdir(os.path.join(original_cam_folder))):
            original_imgs[cam].append(img)
        original_imgs[cam] = original_imgs[cam][:201]
        original_shape = tuple([int(i) for i in cv2.imread(os.path.join(original_cam_folder, original_imgs[cam][0])).shape[:2]])
        if original_shape != cams_shape[cams.index(cam)]:
            cams_to_resize.append((cam, original_shape))

    for cam, original_shape in cams_to_resize:
        cam_folder = os.path.join(output_root, 'rgb', cam)
        for img in os.listdir(cam_folder):
            img_path = os.path.join(cam_folder, img)
            img_data = cv2.imread(img_path)
            resized_img_data = cv2.resize(img_data, (original_shape[1], original_shape[0]))
            cv2.imwrite(img_path, resized_img_data)
            # print(img_path, original_shape)

    for cam in cams:
        cam_folder = os.path.join(output_root, 'rgb', cam)
        for i, img in enumerate(sorted(os.listdir(cam_folder))):
            img_path = os.path.join(cam_folder, img)
            dst_img_path = os.path.join(uniscene_root, 'pvbGt/cameras', cam, original_imgs[cam][i])
            # print(img_path, dst_img_path)
            shutil.copyfile(img_path, dst_img_path)
