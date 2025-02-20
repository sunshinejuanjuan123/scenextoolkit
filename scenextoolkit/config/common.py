import os


class CommonSettings:
    aoss_conf = os.path.join(os.path.dirname(__file__), 'aoss.conf')
    scenextoolkit_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
    yolo_model_path = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../test/model/yolo11m.pt'))
