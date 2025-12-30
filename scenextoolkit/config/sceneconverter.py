class PapGt2UnisceneConfig:

    SDC_TRACK_INDEX: int
    COORDINATE_SYSTEM: int
    CRS: int
    AGENT_QUALITY: int
    SDC_SHAPE_DIMENSIONS: dict
    USE_AZIMUTH: bool
    SPEED_ERR_THRESHOLD: float
    USE_LOCAL: bool
    IS_PRELABEL: int
    EGO_PVB_LABEL: str
    DAYTIME_ONLY: bool
    USE_LIDAR_POSE: bool  # 是否使用 LiDAR SLAM 位姿（slam_pose.csv）
    
    # 全局统一地图配置 - 用于确保所有 case 使用相同的 ENU 原点
    # GLOBAL_HDMAP_PATH: str = "/mnt/iag/zhangjiahao1/case_product/map_raw/gaosu_12_5_clip_hdmap.json"
    GLOBAL_HDMAP_PATH: str = "/mnt/iag/zhangjiahao1/case_product/map_raw/cut_lingang_hdmap.json"
    # GLOBAL_HDMAP_PATH: str = "/mnt/iag/zhangjiahao1/case_product/map_raw/gaosu_hdmap.json"
    
    USE_GLOBAL_HDMAP: bool = True  # 是否启用全局统一地图

    @staticmethod
    def default():
        PapGt2UnisceneConfig.SDC_TRACK_INDEX = 0
        PapGt2UnisceneConfig.COORDINATE_SYSTEM = 1  # enu
        PapGt2UnisceneConfig.CRS = 1  # WGS84
        PapGt2UnisceneConfig.AGENT_QUALITY = 3  # High Quality
        PapGt2UnisceneConfig.SDC_SHAPE_DIMENSIONS = {"width": 1.842, "length": 4.928, "height": 1.528}
        PapGt2UnisceneConfig.USE_AZIMUTH = True
        PapGt2UnisceneConfig.SPEED_ERR_THRESHOLD = 1.0
        PapGt2UnisceneConfig.USE_LOCAL = False
        PapGt2UnisceneConfig.IS_PRELABEL = 0
        PapGt2UnisceneConfig.EGO_PVB_LABEL = "VEHICLE_CAR"
        PapGt2UnisceneConfig.DAYTIME_ONLY = False
        PapGt2UnisceneConfig.USE_LIDAR_POSE = True  # 默认使用 LiDAR SLAM 位姿（slam_pose.csv）
        
    @staticmethod
    def papgt_prelabel():
        PapGt2UnisceneConfig.default()
        PapGt2UnisceneConfig.SPEED_ERR_THRESHOLD = 9999.0
        PapGt2UnisceneConfig.IS_PRELABEL = 1

    @staticmethod
    def zhiji_papgt():
        PapGt2UnisceneConfig.default()
        PapGt2UnisceneConfig.USE_AZIMUTH = False  # yaw不使用航向角
        PapGt2UnisceneConfig.SPEED_ERR_THRESHOLD = 9999.0
        PapGt2UnisceneConfig.USE_LOCAL = True

    @staticmethod
    def zhiji_papgt_prelabel():
        # zhiji_200(362)
        PapGt2UnisceneConfig.zhiji_papgt()
        PapGt2UnisceneConfig.IS_PRELABEL = 1

    @staticmethod
    def zhiji_papgt_prelabel_old():
        # zhiji_500
        PapGt2UnisceneConfig.zhiji_papgt()
        PapGt2UnisceneConfig.IS_PRELABEL = 2


def update_productline(productline: str, filters=[]):
    if productline == "zhiji_papgt":
        PapGt2UnisceneConfig.zhiji_papgt()
    elif productline == "zhiji_papgt_prelabel":
        PapGt2UnisceneConfig.zhiji_papgt_prelabel()
    elif productline == "zhiji_papgt_prelabel_old":
        PapGt2UnisceneConfig.zhiji_papgt_prelabel_old()
    elif productline == "papgt_prelabel":
        PapGt2UnisceneConfig.papgt_prelabel()
    elif productline == "":
        PapGt2UnisceneConfig.default()
    else:
        PapGt2UnisceneConfig.default()

    if "daytime" in filters:
        PapGt2UnisceneConfig.DAYTIME_ONLY = True

    if "no_lidar_pose" in filters:
        PapGt2UnisceneConfig.USE_LIDAR_POSE = False


update_productline("")


class NuScenes2UnisceneConfig:
    SDC_TRACK_INDEX = 0
    COORDINATE_SYSTEM = 1  # enu
    CRS = 1  # WGS84
    AGENT_QUALITY = 3  # High Quality
    SDC_SHAPE_DIMENSIONS = {"width": 1.842, "length": 4.928, "height": 1.528}
