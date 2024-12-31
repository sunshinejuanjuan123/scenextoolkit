class PapGt2UnisceneConfig:
    SDC_TRACK_INDEX = 0
    COORDINATE_SYSTEM = 1  # enu
    CRS = 1  # GCJ02 tencent map / WGS84 sensetime map --> WGS84
    AGENT_QUALITY = 3  # High Quality
    SDC_SHAPE_DIMENSIONS = {"width": 1.842, "length": 4.928, "height": 1.528}


class NuScenes2UnisceneConfig:
    SDC_TRACK_INDEX = 0
    COORDINATE_SYSTEM = 1  # enu
    CRS = 1  # WGS84
    AGENT_QUALITY = 3  # High Quality
    SDC_SHAPE_DIMENSIONS = {"width": 1.842, "length": 4.928, "height": 1.528}
