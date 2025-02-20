PYTHON_PATH="${1:-$(which python)}"
cd
$PYTHON_PATH -c "from ultralytics import YOLO;from scenextoolkit.config.common import CommonSettings;YOLO(CommonSettings.yolo_model_path)"