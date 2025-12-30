#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/04 17:40:05
@Desc:

临时下载

"""
import os
import shutil

import json

from scenextoolkit.utils.log import get_uniscene_logger
from scenextoolkit.utils.time import is_daytime
from scenextoolkit.utils.aoss import WarpedClient
from scenextoolkit.utils.file import load_dict_data
from scenextoolkit.utils.map_getter import get_tencent_hdmap_from_csv, is_in_sensetime_hdmap_boundary, get_sensetime_hdmap, hdmap_tencent_to_sensetime
from scenextoolkit.utils.exception import exception_handler
from scenextoolkit.config.map import delivery_mapping, SenseautoHDMap
from scenextoolkit.config.sceneconverter import PapGt2UnisceneConfig


def download_parser_data(parser_path: str, save_path: str, client: WarpedClient, download_sensor: bool = False):
    """
    下载解析数据
    :param parser_path: 解析器路径
    :param anno_path: 标注路径
    :param save_path: 保存路径
    :param client: WarpedClient实例
    :param download_sensor: 是否下载传感器数据
    :return:
    """

    os.makedirs(save_path, exist_ok=True)

    # 1 下载传感器数据
    if download_sensor:
        client.copy_tree_2_local(os.path.join(parser_path, "camera"), os.path.join(save_path, "camera"), include=["*.png", "*.jpg"])
        client.copy_tree_2_local(os.path.join(parser_path, "lidar"), os.path.join(save_path, "lidar"), include=["*.pcd"])

    # 2 下载传感器校准
    client.copy_tree_2_local(os.path.join(parser_path, "calib"), os.path.join(save_path, "calib"))

    # 3 下载定位信息
    ved_remote_path = os.path.join(parser_path, "ved")
    ved_local_path = os.path.join(save_path, "ved")
    
    print(f"[INFO] 开始下载 ved 目录: {ved_remote_path} -> {ved_local_path}")
    
    # 检查远端是否存在 ved 目录
    if not client.contains(ved_remote_path):
        print(f"[WARNING] 远端不存在 ved 目录: {ved_remote_path},尝试查找其他定位数据...")
        # 尝试查找其他可能的定位数据目录
        alternative_found = False
        for alternative in ["localization", "pose", "gnss"]:
            alt_path = os.path.join(parser_path, alternative)
            if client.contains(alt_path):
                print(f"[INFO] 找到替代目录: {alt_path}")
                ved_remote_path = alt_path
                alternative_found = True
                break
        
        if not alternative_found:
            print(f"[WARNING] 未找到替代定位目录,ved 可能在父目录中已存在")
    
    # 下载 ved 目录
    try:
        client.copy_tree_2_local(ved_remote_path, ved_local_path)
    except Exception as e:
        print(f"[WARNING] ved 目录下载异常: {e}")
    
    # 验证 ved 目录是否存在
    if not os.path.exists(ved_local_path):
        raise FileNotFoundError(f"ved 目录下载失败: {ved_local_path}")
    
    # 列出 ved 目录内容用于调试
    ved_files = os.listdir(ved_local_path) if os.path.exists(ved_local_path) else []
    print(f"[INFO] ved 目录包含 {len(ved_files)} 个文件/文件夹")

    # zhiji - 如果不存在 bynav_inspva.csv,则从 nav_inspva.csv 复制
    nav_inspva_path = os.path.join(save_path, "ved", "nav_inspva.csv")
    bynav_inspva_path = os.path.join(save_path, "ved", "bynav_inspva.csv")
    
    # 智能查找 CSV 文件
    csv_files = [f for f in ved_files if f.endswith('.csv')]
    print(f"[INFO] ved 目录中的 CSV 文件: {csv_files}")
    
    if not os.path.exists(bynav_inspva_path):
        if os.path.exists(nav_inspva_path):
            shutil.copy(nav_inspva_path, bynav_inspva_path)
            print(f"[INFO] 已从 nav_inspva.csv 复制到 bynav_inspva.csv")
        elif csv_files:
            # 优先查找包含 'inspva' 或 'pose' 的文件
            preferred_csv = None
            for csv_file in csv_files:
                if 'inspva' in csv_file.lower():
                    preferred_csv = csv_file
                    break
            
            if not preferred_csv:
                for csv_file in csv_files:
                    if 'pose' in csv_file.lower():
                        preferred_csv = csv_file
                        break
            
            # 如果没找到偏好文件,使用第一个 CSV
            if not preferred_csv:
                preferred_csv = csv_files[0]
            
            first_csv = os.path.join(ved_local_path, preferred_csv)
            shutil.copy(first_csv, bynav_inspva_path)
            print(f"[INFO] 已从 {preferred_csv} 复制到 bynav_inspva.csv")
        else:
            print(f"[ERROR] 找不到任何 CSV 文件,ved 目录内容: {ved_files}")
            raise FileNotFoundError(f"缺少必要的定位 CSV 文件,ved 目录中没有找到任何 .csv 文件,请检查远端数据是否完整")

    # 4 下载切片地图
    #  修改: 统一使用全局地图文件,确保所有 case 的 ENU 原点一致
    if PapGt2UnisceneConfig.USE_GLOBAL_HDMAP and os.path.exists(PapGt2UnisceneConfig.GLOBAL_HDMAP_PATH):
        import shutil
        print(f"[INFO] 使用统一的全局地图: {PapGt2UnisceneConfig.GLOBAL_HDMAP_PATH}")
        print(f"[INFO]    → 复制到: {os.path.join(save_path, 'clip_hdmap.json')}")
        shutil.copy(PapGt2UnisceneConfig.GLOBAL_HDMAP_PATH, os.path.join(save_path, "clip_hdmap.json"))
        print(f"[INFO] 地图复制成功,所有 case 将使用统一的 ENU 原点")
    else:
        if PapGt2UnisceneConfig.USE_GLOBAL_HDMAP:
            print(f"[WARNING] 全局地图不存在: {PapGt2UnisceneConfig.GLOBAL_HDMAP_PATH}")
            print(f"[WARNING]    将使用旧逻辑下载地图 (可能导致 ENU 原点不一致)")
        
        # 降级到原有逻辑
        if is_in_sensetime_hdmap_boundary(os.path.join(save_path, "ved", "bynav_inspva.csv")) or SenseautoHDMap.force_target_map is True:
            get_sensetime_hdmap(os.path.join(save_path, "ved", "bynav_inspva.csv"), dst_path=os.path.join(save_path, "clip_hdmap.json"))
        else:
            if client.contains(os.path.join(parser_path, "clip_hdmap.json")):
                client.download_file(os.path.join(parser_path, "clip_hdmap.json"), os.path.join(save_path, "clip_hdmap.json"))
                hdmap_tencent_to_sensetime(os.path.join(save_path, "clip_hdmap.json"))
            else:
                try:
                    get_tencent_hdmap_from_csv(os.path.join(save_path, "ved", "bynav_inspva.csv"), os.path.join(save_path, "clip_hdmap.json"))
                    hdmap_tencent_to_sensetime(os.path.join(save_path, "clip_hdmap.json"))
                except Exception as e:
                    print("no map found")

    # 5 下载自车信息
    client.copy_tree_2_local(os.path.join(parser_path, "canbus"), os.path.join(save_path, "canbus"))

    # 6 下载解析数据数据血缘
    client.download_file(os.path.join(parser_path, "data-tag.json"), os.path.join(save_path, "data-tag.json"))


@exception_handler
def download_papgt_data(item: dict, save_path: str, client: WarpedClient, download_sensor: bool = False, custom_output_path: str = None):
    """
    下载papgt的传感器数据
    :param parser_path: 解析器路径
    :param anno_path: 标注路径
    :param save_path: 保存路径
    :param client: WarpedClient实例
    :param download_sensor: 是否下载传感器数据
    :param custom_output_path: 自定义输出路径(完整路径),如果提供则覆盖默认路径
    :return:
    """
    try:

        if "refine_anno" in item:
            anno_path = client.fix_prefix(item["refine_anno"])
        else:
            anno_path = client.fix_prefix(item["anno"])

        if not PapGt2UnisceneConfig.IS_PRELABEL == 2 or not "anno_backflow" in item:
            anno_gt_path = anno_path
        else:
            anno_gt_path = client.fix_prefix(item["meta_json"].replace("meta.json", "meta_pvb_post_process.jsonl"))

        if not PapGt2UnisceneConfig.IS_PRELABEL == 1:
            datatag_json = json.load(client.get_text_file_by_s3_key(client.fix_prefix(
                item["meta_json"].replace("meta.json", "data-tag.json"))))
            parser_s3Path = client.fix_prefix(datatag_json["father_data_link"])
        else:
            datatag_json = json.load(client.get_text_file_by_s3_key(client.fix_prefix(item["meta_json"])))
            parser_s3Path = client.fix_prefix(datatag_json["data_parsed"])
            anno_path = os.path.join(parser_s3Path, "dummyfile.txt")

        parser_name = parser_s3Path.split("/")[-1]
        
        # 使用自定义路径或默认路径
        if custom_output_path:
            localPath = custom_output_path
        else:
            localPath = os.path.join(save_path, parser_name)
        
        pvbLocalPath = os.path.join(localPath, "pvbGt")

        if PapGt2UnisceneConfig.DAYTIME_ONLY and not is_daytime(parser_name) == True:
            raise ValueError("Only convert Day time data")

        os.makedirs(localPath, exist_ok=True)
        logger = get_uniscene_logger(localPath)
        if item["root"] == "":
            item["root"] = parser_s3Path
        with open(os.path.join(localPath, "data-src.json"), "w") as f:
            json.dump(item, f)

        os.makedirs(pvbLocalPath, exist_ok=True)
        with open(os.path.join(pvbLocalPath, "data-tag.json"), "w") as f:
            json.dump(datatag_json, f)

        os.makedirs(localPath, exist_ok=True)

        # 1 下载解析数据
        download_parser_data(parser_s3Path, os.path.join(localPath, "pilotGtParser"), client, False)

        # 2 下载标注数据
        client.download_file(anno_gt_path, os.path.join(localPath, "pvbGt", "gt.jsonl"))

        # 3 下载pvb传感器数据

        # check 是否使用pilotGtParser作为传感器
        usePilotGt = False
        gt_json = json.loads(open(os.path.join(localPath, "pvbGt", "gt.jsonl"), "r").readlines()[0])
        if "sensors" in gt_json:
            camera_data_path = gt_json["sensors"]["cameras"]["center_camera_fov120"]["data_path"]
            print(f"[DEBUG] gt.jsonl 中的 camera_data_path: {camera_data_path}")
            # 判断是否使用 pilotGtParser: 路径包含 "camera/" 或 "/camera/" 或包含 S3 前缀
            usePilotGt = (camera_data_path.startswith("camera/") or 
                         "/camera/" in camera_data_path or 
                         "s3://" in camera_data_path)
        
        print(f"[INFO] usePilotGt = {usePilotGt}")
        
        # 确定传感器数据的源路径
        if not usePilotGt:
            # 使用 pvbGt 目录下的传感器数据 (cameras/ 目录)
            sensor_base_path = client.fix_prefix(item["anno"])
            anno_path = sensor_base_path
            camera_folder_name = "cameras"  # pvbGt 使用 cameras
        else:
            # 使用 pilotGtParser 目录下的传感器数据 (camera/ 目录)
            sensor_base_path = parser_s3Path
            camera_folder_name = "camera"  # pilotGtParser 使用 camera
        
        print(f"[INFO] sensor_base_path: {sensor_base_path}")
        print(f"[INFO] camera_folder_name: {camera_folder_name}")

        if not usePilotGt:
            logger.info("Use sensor data from pvbGt")
            print(f"[DEBUG] anno_path 目录: {os.path.dirname(anno_path)}")
            
            # 下载 calib
            try:
                client.copy_tree_2_local(os.path.join(os.path.dirname(anno_path), "calib"), 
                                        os.path.join(localPath, "pvbGt", "calib"))
            except Exception as e:
                print(f"[WARNING] calib 下载失败: {e}")
            
            if download_sensor:
                print(f"[DEBUG] 开始下载 cameras 目录...")
                cameras_src = os.path.join(os.path.dirname(anno_path), "cameras")
                cameras_dst = os.path.join(localPath, "pvbGt", "cameras")
                print(f"[DEBUG] 源: {cameras_src}")
                print(f"[DEBUG] 目标: {cameras_dst}")
                client.copy_tree_2_local(cameras_src, cameras_dst, include=["*.png", "*.jpg"])
                
                print(f"[DEBUG] 开始下载 lidar 目录...")
                client.copy_tree_2_local(os.path.join(os.path.dirname(anno_path), "lidar"),
                                         os.path.join(localPath, "pvbGt", "lidar"), include=["*.pcd"])
                print(f"[INFO] 传感器数据下载完成")
            else:
                print(f"[DEBUG] download_sensor=False,只下载第一张图片...")
                for cam in client.list(os.path.join(os.path.dirname(anno_path), "cameras")):
                    client.download_first_object(os.path.join(os.path.dirname(anno_path), "cameras", cam),
                                                 os.path.join(localPath, "pvbGt", "cameras", cam))
        else:
            logger.info("Use sensor data from pilotGtParser")
            print(f"[DEBUG] 从 pilotGtParser 下载传感器数据: {sensor_base_path}")
            
            # 下载 calib
            calib_src = os.path.join(sensor_base_path, "calib")
            calib_dst = os.path.join(localPath, "pvbGt", "calib")
            print(f"[DEBUG] 下载 calib: {calib_src} -> {calib_dst}")
            try:
                client.copy_tree_2_local(calib_src, calib_dst)
            except Exception as e:
                print(f"[WARNING] calib 下载失败: {e}")
            
            if download_sensor:
                # 下载 camera 目录
                camera_src = os.path.join(sensor_base_path, camera_folder_name)
                camera_dst = os.path.join(localPath, "pvbGt", camera_folder_name)
                print(f"[DEBUG] 下载 camera: {camera_src} -> {camera_dst}")
                try:
                    client.copy_tree_2_local(camera_src, camera_dst, include=["*.png", "*.jpg"])
                except Exception as e:
                    print(f"[ERROR] camera 下载失败: {e}")
                    raise
                
                # 下载 lidar 目录
                lidar_src = os.path.join(sensor_base_path, "lidar")
                lidar_dst = os.path.join(localPath, "pvbGt", "lidar")
                print(f"[DEBUG] 下载 lidar: {lidar_src} -> {lidar_dst}")
                try:
                    client.copy_tree_2_local(lidar_src, lidar_dst, include=["*.pcd"])
                except Exception as e:
                    print(f"[WARNING] lidar 下载失败: {e}")
                
                print(f"[INFO] 传感器数据下载完成")
            else:
                print(f"[DEBUG] download_sensor=False,只下载第一张图片...")
                try:
                    for cam in client.list(os.path.join(sensor_base_path, camera_folder_name)):
                        client.download_first_object(os.path.join(sensor_base_path, camera_folder_name, cam),
                                                     os.path.join(localPath, "pvbGt", camera_folder_name, cam))
                except Exception as e:
                    print(f"[WARNING] 下载第一张图片失败: {e}")
    except Exception as e:
        print("Processing Error", e)
        cmd = f"mv {localPath} {localPath}_download_failure"
        print(cmd)
        os.system(cmd)
        raise e


def download_papgt_data_muti(args):
    return download_papgt_data(*args)


def download_from_world_model_list(s3_path_list: list, save_path: str, aoss_conf_path: str, use_multithread: bool = False):
    """
    从 World Model 路径列表下载并处理数据
    
    流程:
    1. 读取 S3 路径列表 (每个路径指向一个 pvb_pre_delivery.json)
    2. 从 S3 下载每个 pvb_pre_delivery.json
    3. 解析并处理每个 delivery 文件中的数据
    
    :param s3_path_list: S3 路径列表,每个路径指向一个 pvb_pre_delivery.json
    :param save_path: 本地保存路径
    :param aoss_conf_path: AOSS 配置文件路径
    :param use_multithread: 是否使用多线程
    """
    import tempfile
    
    client = WarpedClient(aoss_conf_path)
    
    total_cases = len(s3_path_list)
    print(f"[INFO] 开始处理 {total_cases} 个场景的 delivery 文件")
    
    for idx, s3_delivery_path in enumerate(s3_path_list, 1):
        try:
            print(f"\n[INFO] {'='*60}")
            print(f"[INFO] [{idx}/{total_cases}] 处理场景: {s3_delivery_path}")
            print(f"[INFO] {'='*60}")
            
            # 提取场景名称 (用于日志和临时文件)
            case_name = s3_delivery_path.split("/")[-3]  # 例如: 2025_07_20_12_13_04_L2_CN-013_25438_pvbGt
            print(f"[INFO] 场景名称: {case_name}")
            
            # 从 S3 下载 pvb_pre_delivery.json 到临时文件
            with tempfile.NamedTemporaryFile(mode='w', suffix='.json', delete=False, prefix=f'{case_name}_') as tmp_file:
                temp_delivery_path = tmp_file.name
            
            print(f"[INFO] 从 S3 下载 delivery 文件...")
            print(f"[INFO]   源: {s3_delivery_path}")
            print(f"[INFO]   临时文件: {temp_delivery_path}")
            
            # 下载文件
            s3_path_fixed = client.fix_prefix(s3_delivery_path)
            client.download_file(s3_path_fixed, temp_delivery_path)
            
            # 读取 delivery 文件内容
            with open(temp_delivery_path, 'r') as f:
                delivery_data = json.load(f)
            
            print(f"[INFO] Delivery 文件下载成功,包含 {len(delivery_data)} 个数据项")
            
            # 检查是否为多片段数据
            if isinstance(delivery_data, list):
                case_names = [item.get("case_name", "") for item in delivery_data]
                is_multi_segment = (
                    len(delivery_data) > 1 and
                    len(set(case_names)) == 1 and
                    case_names[0] != "" and
                    all("start_ts" in item and "end_ts" in item and "sub_type" in item for item in delivery_data)
                )
                
                if is_multi_segment:
                    print(f"[INFO] 检测到多片段数据,共 {len(delivery_data)} 个片段")
                else:
                    print(f"[INFO] 检测到 {len(delivery_data)} 个独立数据项")
            else:
                print(f"[INFO] 检测到单个数据项")
            
            # 调用原有的处理逻辑 (自动适配单场景/多片段)
            print(f"[INFO] 开始下载和处理数据...")
            download_papgt_scene_by_yaml(temp_delivery_path, save_path, aoss_conf_path, use_multithread, _skip_world_model_check=True)
            
            # 清理临时文件
            os.remove(temp_delivery_path)
            print(f"[INFO] [{idx}/{total_cases}] 场景处理完成: {case_name}")
            
        except Exception as e:
            print(f"[ERROR] [{idx}/{total_cases}] 处理失败: {s3_delivery_path}")
            print(f"[ERROR]   错误: {e}")
            import traceback
            traceback.print_exc()
            continue
    
    print(f"\n[INFO] {'='*60}")
    print(f"[INFO] World Model 批量处理完成!")
    print(f"[INFO]   总场景数: {total_cases}")
    print(f"[INFO]   输出目录: {save_path}")
    print(f"[INFO] {'='*60}\n")


def download_papgt_scene_by_yaml(yaml_path: str, save_path: str, aoss_conf_path: str, use_multithread: bool = False, _skip_world_model_check: bool = False):
    """
    下载yaml文件指定场景下的所有数据
    支持三种数据格式:
    1. 传统单场景数据 (向后兼容)
    2. 多片段数据 (自动检测并处理)
    3. World Model 路径列表 (自动下载并批量处理) 🆕
    
    :param yaml_path: yaml文件路径,支持三种格式:
                      - 单个 dict (传统单场景)
                      - dict 数组 (多片段或多场景)
                      - string 数组 (world_model 路径列表)
    :param save_path: 保存路径
    :param aoss_conf_path: AOSS 配置文件路径
    :param use_multithread: 是否使用多线程下载
    :param _skip_world_model_check: 内部参数,跳过 world_model 检测(防止递归)
    :return:
    """

    client = WarpedClient(aoss_conf_path)

    for key in delivery_mapping:
        if key in yaml_path:
            SenseautoHDMap.map_path = delivery_mapping[key]
            SenseautoHDMap.force_target_map = True

    yaml_dict = load_dict_data(yaml_path)
    
    # 【新功能】检测是否为 World Model 路径列表格式
    # 格式: ["s3://path1/pvb_pre_delivery.json", "s3://path2/pvb_pre_delivery.json", ...]
    if not _skip_world_model_check and isinstance(yaml_dict, list) and len(yaml_dict) > 0 and isinstance(yaml_dict[0], str):
        print(f"[INFO] 检测到 World Model 路径列表,共 {len(yaml_dict)} 个场景")
        download_from_world_model_list(yaml_dict, save_path, aoss_conf_path, use_multithread)
        return
    
    # 原有逻辑继续
    
    # 辅助函数：从 anno 路径中提取 sub_type (pre/post)
    def extract_sub_type_from_anno(anno_path: str) -> str:
        """从 anno 路径提取 sub_type，如 pvb_pre_xxx 或 pvb_post_xxx"""
        if "pvb_pre_" in anno_path or "/pre_" in anno_path:
            return "pre"
        elif "pvb_post_" in anno_path or "/post_" in anno_path:
            return "post"
        return "unknown"
    
    # 【新逻辑】按 case_name 分组，所有片段都生成子目录结构
    # 检查是否所有 item 都包含时间戳字段（标识为片段数据）
    all_have_timestamps = all("start_ts" in item and "end_ts" in item for item in yaml_dict)
    
    if all_have_timestamps and len(yaml_dict) > 0:
        # 按 case_name 分组
        from collections import defaultdict
        case_groups = defaultdict(list)
        for item in yaml_dict:
            case_name = item.get("case_name", "")
            if case_name:
                case_groups[case_name].append(item)
        
        print(f"[INFO] 检测到 {len(case_groups)} 个不同的 case，总共 {len(yaml_dict)} 个片段")
        for case_name, items in case_groups.items():
            print(f"[INFO]   - {case_name}: {len(items)} 个片段")
        
        # 为每个 case 的每个片段创建子目录
        for case_name, items in case_groups.items():
            # 从第一个 item 中获取 parser_name
            first_item = items[0]
            if not PapGt2UnisceneConfig.IS_PRELABEL == 1:
                datatag_json = json.load(client.get_text_file_by_s3_key(client.fix_prefix(
                    first_item["meta_json"].replace("meta.json", "data-tag.json"))))
                parser_s3Path = client.fix_prefix(datatag_json["father_data_link"])
            else:
                # world_model  走的是这个方式
                datatag_json = json.load(client.get_text_file_by_s3_key(client.fix_prefix(first_item["meta_json"])))
                parser_s3Path = client.fix_prefix(datatag_json["data_parsed"])
            
            parser_name = parser_s3Path.split("/")[-1]
            base_case_path = os.path.join(save_path, parser_name)
            
            print(f"[INFO] 处理 case: {case_name} ({len(items)} 个片段)")
            
            for item in items:
                # 为每个片段生成独立的输出路径: {base_output_path}/{parser_name}/{parser_name}_{sub_type}_{start_ts}_{end_ts}
                # 优先使用显式的 sub_type，否则从 anno 路径推断
                sub_type = item.get("sub_type", None)
                if not sub_type:
                    anno_path = item.get("anno", "")
                    sub_type = extract_sub_type_from_anno(anno_path)
                    print(f"[INFO]   从路径推断 sub_type: {sub_type}")
                
                start_ts = item.get("start_ts", "0")
                end_ts = item.get("end_ts", "0")
                segment_folder = f"{parser_name}_{sub_type}_{start_ts}_{end_ts}"
                custom_output_path = os.path.join(base_case_path, segment_folder)
                
                print(f"[INFO]   下载片段: {segment_folder}")
                download_papgt_data(item, save_path, client, True, custom_output_path=custom_output_path)
    else:
        # 传统处理方式（没有时间戳字段的旧格式数据）
        if not use_multithread:
            for item in yaml_dict:
                download_papgt_data(item, save_path, client, True)
        else:
            import multiprocessing as mp
            from tqdm import tqdm

            pool = mp.Pool(8)
            for res in tqdm(pool.imap_unordered(download_papgt_data_muti,
                                                [(clip_data, save_path, client, True) for clip_data in yaml_dict]),
                            total=len(yaml_dict), desc='Downloading files'):
                pass
            pool.close()


if __name__ == "__main__":

    yaml_path = "test/pvbjson/pvb_deliver.json"  # ends with .jsonl/ .json .yaml/
    root_path = "/data/pvbconverter_all/uniscene"
    aoss_conf_path = "/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/aoss.conf"

    download_papgt_scene_by_yaml(
        yaml_path, root_path, aoss_conf_path, use_multithread=False)
