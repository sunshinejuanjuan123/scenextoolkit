
#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: zhangjiahao1@senseauto.com
@Date: 2024/11/20 15:30:00
@Desc: 

合并多片段场景数据

功能:
1. 小case合并: 将同一个大case下的多个片段合并为一个完整场景
2. 大case合并: 将多个大case合并为一个超长场景
3. 自动保留原始片段数据到 segments/ 目录

"""

import os
import json
import jsonlines
import shutil
import pandas as pd
import glob
from typing import List, Dict

from scenextoolkit.utils.log import get_uniscene_logger
from scenextoolkit.sceneconverter.papgt2uniscene.convert import process_one_scene_papgt2uniscene
from scenextoolkit.config.sceneconverter import update_productline
from scenextoolkit.utils.map_getter import hdmap_tencent_to_sensetime

DUMMY_INDEX_MULT = 1000  # ID偏移倍数,防止不同片段的对象ID冲突


def is_segment_case(case_path: str) -> bool:
    """
    判断是否为小case(片段)
    
    判断依据: 目录名包含 _pre_ 或 _post_ 等片段标识
    
    Args:
        case_path: case目录路径
        
    Returns:
        True: 是小case片段
        False: 不是小case片段
    """
    case_name = os.path.basename(case_path)
    segment_keywords = ["_pre_", "_post_", "_event_"]
    return any(keyword in case_name for keyword in segment_keywords)


def find_segment_cases(parent_dir: str) -> List[str]:
    """
    查找某个目录下的所有小case片段
    
    Args:
        parent_dir: 大case目录路径
        
    Returns:
        小case片段路径列表,按时间戳排序
    
    Examples:
        >>> find_segment_cases("/data/waic/2025_07_20_15_17_26_pilotGtParser/")
        [
            ".../2025_07_20_15_17_26_pilotGtParser_pre_1752995847954_1752995867953",
            ".../2025_07_20_15_17_26_pilotGtParser_pre_1752995868053_1752995888053",
            ".../2025_07_20_15_17_26_pilotGtParser_pre_1752995888153_1752995902053"
        ]
    """
    if not os.path.exists(parent_dir):
        raise FileNotFoundError(f"目录不存在: {parent_dir}")
    
    subdirs = [os.path.join(parent_dir, d) for d in os.listdir(parent_dir) 
               if os.path.isdir(os.path.join(parent_dir, d))]
    
    # 过滤出小case片段
    segment_cases = [d for d in subdirs if is_segment_case(d)]
    
    if not segment_cases:
        return []
    
    # 按时间戳排序 (从目录名提取时间戳)
    def extract_timestamp(path: str) -> int:
        """从目录名提取起始时间戳"""
        try:
            parts = os.path.basename(path).split("_")
            # 查找时间戳数字 (13位或更长)
            for part in parts:
                if part.isdigit() and len(part) >= 13:
                    return int(part)
        except:
            pass
        return 0
    
    segment_cases.sort(key=extract_timestamp)
    return segment_cases


def merge_gt_jsonl(segment_cases: List[str], output_dir: str) -> None:
    """
    合并多个片段的 gt.jsonl 文件
    
    策略:
    - 为每个片段的对象ID添加偏移量,防止冲突
    - 按时间顺序合并所有帧
    
    Args:
        segment_cases: 小case片段路径列表
        output_dir: 输出目录
    """
    print(f"[INFO] 合并 gt.jsonl 文件...")
    
    os.makedirs(os.path.join(output_dir, "pvbGt"), exist_ok=True)
    output_jsonl_path = os.path.join(output_dir, "pvbGt", "gt.jsonl")
    
    # 清空输出文件
    if os.path.exists(output_jsonl_path):
        os.remove(output_jsonl_path)
    
    total_frames = 0
    for case_index, segment_path in enumerate(segment_cases):
        gt_jsonl_path = os.path.join(segment_path, "pvbGt", "gt.jsonl")
        
        if not os.path.exists(gt_jsonl_path):
            print(f"[WARNING] 跳过缺失 gt.jsonl 的片段: {os.path.basename(segment_path)}")
            continue
        
        print(f"[INFO]   处理片段 [{case_index + 1}/{len(segment_cases)}]: {os.path.basename(segment_path)}")
        
        with jsonlines.open(gt_jsonl_path) as reader:
            for gt_frame in reader:
                # 为每个片段的对象ID添加偏移量
                for obj in gt_frame.get("Objects", []):
                    obj["id"] += case_index * DUMMY_INDEX_MULT
                
                # 追加到输出文件
                with jsonlines.open(output_jsonl_path, mode="a") as writer:
                    writer.write(gt_frame)
                
                total_frames += 1
    
    print(f"[INFO] gt.jsonl 合并完成,总帧数: {total_frames}")


def merge_ved_csv(segment_cases: List[str], output_dir: str) -> None:
    """
    合并多个片段的 ved CSV 文件
    
    合并文件:
    - bynav_inspva.csv (必需)
    - slam_pose.csv (可选)
    - 其他所有 CSV 文件
    
    Args:
        segment_cases: 小case片段路径列表
        output_dir: 输出目录
    """
    print(f"[INFO] 合并 ved CSV 文件...")
    
    os.makedirs(os.path.join(output_dir, "pilotGtParser", "ved"), exist_ok=True)
    
    # 收集所有CSV文件名
    all_csv_files = set()
    for segment_path in segment_cases:
        ved_dir = os.path.join(segment_path, "pilotGtParser", "ved")
        if os.path.exists(ved_dir):
            csv_files = [f for f in os.listdir(ved_dir) if f.endswith('.csv')]
            all_csv_files.update(csv_files)
    
    if not all_csv_files:
        print(f"[WARNING] 未找到任何CSV文件")
        return
    
    print(f"[INFO]   发现 {len(all_csv_files)} 个CSV文件类型")
    
    # 合并每个CSV文件
    for csv_file in sorted(all_csv_files):
        dfs = []
        missing_count = 0
        
        for segment_path in segment_cases:
            csv_path = os.path.join(segment_path, "pilotGtParser", "ved", csv_file)
            
            if os.path.exists(csv_path):
                try:
                    df = pd.read_csv(csv_path)
                    dfs.append(df)
                except Exception as e:
                    print(f"[WARNING] 读取失败 {csv_file} from {os.path.basename(segment_path)}: {e}")
                    missing_count += 1
            else:
                missing_count += 1
        
        if not dfs:
            print(f"[WARNING] 所有片段都缺少 {csv_file},跳过")
            continue
        
        # 合并并保存
        try:
            merged_df = pd.concat(dfs, ignore_index=True)
            output_csv_path = os.path.join(output_dir, "pilotGtParser", "ved", csv_file)
            merged_df.to_csv(output_csv_path, index=False)
            
            print(f"[INFO]   {csv_file}: 合并 {len(dfs)} 个片段,总行数: {len(merged_df)}")
            if missing_count > 0:
                print(f"[INFO]      {missing_count} 个片段缺少此文件")
        except Exception as e:
            print(f"[ERROR] 合并失败 {csv_file}: {e}")


def merge_sensor_data(segment_cases: List[str], output_dir: str) -> None:
    """
    合并多个片段的传感器数据
    
    合并文件夹:
    - pvbGt/camera/
    - pvbGt/lidar/
    - pvbGt/calib/
    - pvbGt/masks/
    - pilotGtParser/calib/
    - pilotGtParser/canbus/
    
    策略: 直接复制所有文件 (文件名包含时间戳,不会冲突)
    
    Args:
        segment_cases: 小case片段路径列表
        output_dir: 输出目录
    """
    print(f"[INFO] 合并传感器数据...")
    
    sensor_dirs = [
        ("pvbGt", "camera"),
        ("pvbGt", "lidar"),
        ("pvbGt", "calib"),
        ("pvbGt", "masks"),
        ("pilotGtParser", "calib"),
        ("pilotGtParser", "canbus")
    ]
    
    for parent_dir, sensor_type in sensor_dirs:
        output_sensor_dir = os.path.join(output_dir, parent_dir, sensor_type)
        os.makedirs(output_sensor_dir, exist_ok=True)
        
        copied_files = 0      # 新复制的文件
        skipped_files = 0     # 已存在跳过的文件
        missing_count = 0     # 缺少源目录的片段数
        
        for segment_path in segment_cases:
            source_dir = os.path.join(segment_path, parent_dir, sensor_type)
            
            if not os.path.exists(source_dir):
                missing_count += 1
                continue
            
            # 复制所有文件
            for root, dirs, files in os.walk(source_dir):
                for file in files:
                    src_file = os.path.join(root, file)
                    
                    # 保持相对路径结构
                    rel_path = os.path.relpath(src_file, source_dir)
                    dst_file = os.path.join(output_sensor_dir, rel_path)
                    
                    # 创建目标目录
                    os.makedirs(os.path.dirname(dst_file), exist_ok=True)
                    
                    # 复制文件（改进逻辑）
                    if not os.path.exists(dst_file):
                        shutil.copy2(src_file, dst_file)
                        copied_files += 1
                    else:
                        # 文件已存在，检查是否为相同文件（可选：验证文件大小）
                        src_size = os.path.getsize(src_file)
                        dst_size = os.path.getsize(dst_file)
                        if src_size != dst_size:
                            print(f"[WARNING] 文件冲突: {rel_path} (源:{src_size}B, 目标:{dst_size}B)")
                        skipped_files += 1
        
        # 改进统计输出
        total_files = copied_files + skipped_files
        if total_files > 0:
            if copied_files > 0:
                print(f"[INFO]   {parent_dir}/{sensor_type}: 复制 {copied_files} 个新文件, 跳过 {skipped_files} 个已存在")
            else:
                print(f"[INFO]   {parent_dir}/{sensor_type}: 所有 {skipped_files} 个文件已存在（跳过复制）")
            if missing_count > 0:
                print(f"[INFO]      {missing_count} 个片段缺少此目录")
        else:
            print(f"[WARNING] {parent_dir}/{sensor_type}: 所有片段都缺少此目录")


def merge_ved_text_files(segment_cases: List[str], output_dir: str) -> None:
    """
    合并 ved 目录下的其他文本文件
    
    合并文件:
    - enu_origin.txt
    - lla_origin.txt
    - trajectory.json
    - 其他文本文件（取第一个片段的）
    
    Args:
        segment_cases: 小case片段路径列表
        output_dir: 输出目录
    """
    print(f"[INFO] 合并 ved 文本文件...")
    
    # 收集所有文本文件
    all_text_files = set()
    for segment_path in segment_cases:
        ved_dir = os.path.join(segment_path, "pilotGtParser", "ved")
        if os.path.exists(ved_dir):
            text_files = [f for f in os.listdir(ved_dir) 
                         if not f.endswith('.csv') and os.path.isfile(os.path.join(ved_dir, f))]
            all_text_files.update(text_files)
    
    if not all_text_files:
        print(f"[INFO]   未找到其他文本文件")
        return
    
    output_ved_dir = os.path.join(output_dir, "pilotGtParser", "ved")
    os.makedirs(output_ved_dir, exist_ok=True)
    
    # 复制每个文本文件（使用第一个存在的片段）
    for text_file in sorted(all_text_files):
        for segment_path in segment_cases:
            src_file = os.path.join(segment_path, "pilotGtParser", "ved", text_file)
            
            if os.path.exists(src_file):
                dst_file = os.path.join(output_ved_dir, text_file)
                shutil.copy2(src_file, dst_file)
                print(f"[INFO]   {text_file}: 从 {os.path.basename(segment_path)} 复制")
                break
        else:
            print(f"[WARNING] 所有片段都缺少 {text_file}")


def merge_log_files(segment_cases: List[str], output_dir: str) -> None:
    """
    合并 log 目录（使用第一个片段的log作为基础）
    
    Args:
        segment_cases: 小case片段路径列表
        output_dir: 输出目录
    """
    print(f"[INFO] 合并 log 目录...")
    
    output_log_dir = os.path.join(output_dir, "log")
    
    # 使用第一个存在log目录的片段
    for segment_path in segment_cases:
        source_log_dir = os.path.join(segment_path, "log")
        
        if os.path.exists(source_log_dir):
            # 复制整个log目录
            if os.path.exists(output_log_dir):
                shutil.rmtree(output_log_dir)
            shutil.copytree(source_log_dir, output_log_dir)
            print(f"[INFO]   log目录: 从 {os.path.basename(segment_path)} 复制")
            return
    
    print(f"[WARNING] 所有片段都缺少 log 目录")


def merge_hdmap(segment_cases: List[str], output_dir: str) -> None:
    """
    合并或复制地图文件
    
    策略:
    1. 优先使用全局统一地图 (确保 ENU 原点一致)
    2. 降级到第一个片段的地图
    
    Args:
        segment_cases: 小case片段路径列表
        output_dir: 输出目录
    """
    print(f"[INFO] 处理地图文件...")
    
    from scenextoolkit.config.sceneconverter import PapGt2UnisceneConfig
    
    output_hdmap_path = os.path.join(output_dir, "pilotGtParser", "clip_hdmap.json")
    os.makedirs(os.path.dirname(output_hdmap_path), exist_ok=True)
    
    # 优先使用全局统一地图
    if PapGt2UnisceneConfig.USE_GLOBAL_HDMAP and os.path.exists(PapGt2UnisceneConfig.GLOBAL_HDMAP_PATH):
        shutil.copy2(PapGt2UnisceneConfig.GLOBAL_HDMAP_PATH, output_hdmap_path)
        print(f"[INFO]   使用全局统一地图: {PapGt2UnisceneConfig.GLOBAL_HDMAP_PATH}")
        print(f"[INFO]   所有合并后的 case 将使用统一的 ENU 原点")
        return
    
    # 降级: 查找第一个存在地图的片段
    for segment_path in segment_cases:
        hdmap_path = os.path.join(segment_path, "pilotGtParser", "clip_hdmap.json")
        
        if os.path.exists(hdmap_path):
            shutil.copy2(hdmap_path, output_hdmap_path)
            print(f"[INFO]   复制地图文件: {os.path.basename(segment_path)}")
            print(f"[WARNING] 使用片段地图,可能导致 ENU 原点不一致")
            return
    
    print(f"[WARNING] 所有片段都缺少地图文件")


def merge_data_tags(segment_cases: List[str], output_dir: str) -> None:
    """
    合并数据血缘信息
    
    Args:
        segment_cases: 小case片段路径列表
        output_dir: 输出目录
    """
    print(f"[INFO] 合并数据血缘...")
    
    data_tags = []
    for segment_path in segment_cases:
        data_tag_path = os.path.join(segment_path, "pvbGt", "data-tag.json")
        
        if os.path.exists(data_tag_path):
            with open(data_tag_path, "r") as f:
                data_tag = json.load(f)
                
                # 兼容不同的数据结构
                if isinstance(data_tag, dict) and "data_parsed" in data_tag:
                    data_tags.append(data_tag["data_parsed"])
                elif isinstance(data_tag, list):
                    data_tags.extend(data_tag)
                else:
                    data_tags.append(data_tag)
    
    if data_tags:
        output_tag_path = os.path.join(output_dir, "pvbGt", "data-tag.json")
        os.makedirs(os.path.dirname(output_tag_path), exist_ok=True)
        
        with open(output_tag_path, "w") as f:
            json.dump({"merged_segments": data_tags}, f, indent=2)
        
        print(f"[INFO]   合并 {len(data_tags)} 个数据血缘记录")


def merge_data_src(segment_cases: List[str], output_dir: str) -> None:
    """
    合并 data-src.json 文件
    
    策略:
    1. 如果所有片段的 data-src.json 完全相同 → 保留一份
    2. 如果不同 → 合并成列表,记录每个片段的来源
    
    Args:
        segment_cases: 小case片段路径列表
        output_dir: 输出目录
    """
    print(f"[INFO] 合并 data-src.json...")
    
    data_srcs = []
    first_data_src = None
    all_same = True
    
    for segment_path in segment_cases:
        data_src_path = os.path.join(segment_path, "data-src.json")
        
        if os.path.exists(data_src_path):
            with open(data_src_path, "r") as f:
                data_src = json.load(f)
                data_srcs.append({
                    "segment_name": os.path.basename(segment_path),
                    "data_src": data_src
                })
                
                if first_data_src is None:
                    first_data_src = data_src
                elif data_src != first_data_src:
                    all_same = False
    
    if not data_srcs:
        print(f"[WARNING] 所有片段都缺少 data-src.json")
        return
    
    output_src_path = os.path.join(output_dir, "data-src.json")
    
    if all_same and len(data_srcs) > 0:
        # 所有片段的 data-src 相同,只保留一份
        with open(output_src_path, "w") as f:
            json.dump(first_data_src, f, indent=2)
        print(f"[INFO]   data-src.json 一致,保留一份")
    else:
        # 不同片段的 data-src 不同,保存为列表
        with open(output_src_path, "w") as f:
            json.dump({
                "merged_from": len(data_srcs),
                "segments": data_srcs
            }, f, indent=2)
        print(f"[INFO]   data-src.json 不一致,合并为列表 ({len(data_srcs)} 个片段)")


def archive_segment_cases(parent_dir: str, segment_cases: List[str]) -> None:
    """
    将小case片段移动到 segments/ 存档目录
    
    Args:
        parent_dir: 大case目录路径
        segment_cases: 小case片段路径列表
    """
    print(f"[INFO] 归档小case片段...")
    
    segments_dir = os.path.join(parent_dir, "segments")
    os.makedirs(segments_dir, exist_ok=True)
    
    for segment_path in segment_cases:
        segment_name = os.path.basename(segment_path)
        archive_path = os.path.join(segments_dir, segment_name)
        
        if os.path.exists(archive_path):
            print(f"[WARNING] 存档已存在,跳过: {segment_name}")
            continue
        
        shutil.move(segment_path, archive_path)
        print(f"[INFO]   归档: {segment_name}")
    
    print(f"[INFO] 归档完成,共 {len(segment_cases)} 个片段")


def merge_segments_in_case(case_dir: str, productline: str = "papgt_prelabel", keep_segments: bool = True) -> str:
    """
    合并一个大case目录下的所有小case片段
    
    流程:
    1. 检测小case片段
    2. 合并所有数据 (gt.jsonl, ved CSV, 传感器数据等)
    3. 重新生成 plannerGt 和 simOpenx
    4. 归档原始小case片段到 segments/ 目录
    
    Args:
        case_dir: 大case目录路径
        productline: 产品线配置
        keep_segments: 是否保留原始片段 (移动到 segments/ 目录)
        
    Returns:
        合并后的大case路径
        
    Examples:
        >>> merge_segments_in_case("/data/waic/2025_07_20_15_17_26_pilotGtParser/")
        "/data/waic/2025_07_20_15_17_26_pilotGtParser/merged/"
    """
    print(f"\n[INFO] {'='*70}")
    print(f"[INFO] 开始合并大case: {os.path.basename(case_dir)}")
    print(f"[INFO] {'='*70}\n")
    
    # 1. 查找所有小case片段
    segment_cases = find_segment_cases(case_dir)
    
    if not segment_cases:
        print(f"[WARNING] 未找到小case片段,跳过")
        return None
    
    print(f"[INFO] 找到 {len(segment_cases)} 个小case片段:")
    for i, segment_path in enumerate(segment_cases, 1):
        print(f"[INFO]   [{i}] {os.path.basename(segment_path)}")
    
    # 2. 创建合并输出目录
    merged_dir = os.path.join(case_dir, "merged")
    
    if os.path.exists(merged_dir):
        print(f"[WARNING] 合并目录已存在,将删除重建: {merged_dir}")
        shutil.rmtree(merged_dir)
    
    os.makedirs(merged_dir, exist_ok=True)
    
    # 3. 合并数据
    print(f"\n[INFO] 开始合并数据...\n")
    
    merge_gt_jsonl(segment_cases, merged_dir)
    merge_ved_csv(segment_cases, merged_dir)
    merge_ved_text_files(segment_cases, merged_dir)
    merge_sensor_data(segment_cases, merged_dir)
    merge_hdmap(segment_cases, merged_dir)
    merge_data_tags(segment_cases, merged_dir)
    merge_data_src(segment_cases, merged_dir)
    merge_log_files(segment_cases, merged_dir)
    
    # 4. 重新生成 plannerGt 和 simOpenx
    print(f"\n[INFO] 重新生成 plannerGt 和 simOpenx...\n")
    
    update_productline(productline)
    try:
        process_one_scene_papgt2uniscene(merged_dir)
        print(f"[INFO] plannerGt 和 simOpenx 生成成功")
    except Exception as e:
        print(f"[ERROR] 生成失败: {e}")
        raise e
    
    # 5. 归档原始片段
    if keep_segments:
        print(f"\n[INFO] 归档原始小case片段...\n")
        archive_segment_cases(case_dir, segment_cases)
    
    print(f"\n[INFO] {'='*70}")
    print(f"[INFO] 大case合并完成!")
    print(f"[INFO]   输出路径: {merged_dir}")
    print(f"[INFO]   片段数量: {len(segment_cases)}")
    if keep_segments:
        print(f"[INFO]   原始片段已归档到: {os.path.join(case_dir, 'segments/')}")
    print(f"[INFO] {'='*70}\n")
    
    return merged_dir


def merge_multiple_cases(case_dirs: List[str], output_dir: str, productline: str = "papgt_prelabel") -> str:
    """
    合并多个大case为一个超长场景
    
    适用场景: 将多个独立的场景拼接为一个连续的长场景
    
    Args:
        case_dirs: 大case目录路径列表 (可以是已合并的 merged/ 目录)
        output_dir: 输出目录路径
        productline: 产品线配置
        
    Returns:
        合并后的超长场景路径
        
    Examples:
        >>> merge_multiple_cases(
        ...     ["/data/waic/case1/merged/", "/data/waic/case2/merged/"],
        ...     "/data/waic/super_long_case/"
        ... )
    """
    print(f"\n[INFO] {'='*70}")
    print(f"[INFO] 开始合并多个大case为超长场景")
    print(f"[INFO] {'='*70}\n")
    
    print(f"[INFO] 待合并的大case:")
    for i, case_dir in enumerate(case_dirs, 1):
        print(f"[INFO]   [{i}] {case_dir}")
    
    # 创建输出目录
    if os.path.exists(output_dir):
        print(f"[WARNING] 输出目录已存在,将删除重建: {output_dir}")
        shutil.rmtree(output_dir)
    
    os.makedirs(output_dir, exist_ok=True)
    
    # 合并数据 (复用小case合并逻辑)
    print(f"\n[INFO] 开始合并数据...\n")
    
    merge_gt_jsonl(case_dirs, output_dir)
    merge_ved_csv(case_dirs, output_dir)
    merge_ved_text_files(case_dirs, output_dir)
    merge_sensor_data(case_dirs, output_dir)
    merge_hdmap(case_dirs, output_dir)
    merge_data_tags(case_dirs, output_dir)
    merge_data_src(case_dirs, output_dir)
    merge_log_files(case_dirs, output_dir)
    
    # 重新生成 plannerGt 和 simOpenx
    print(f"\n[INFO] 重新生成 plannerGt 和 simOpenx...\n")
    
    update_productline(productline)
    try:
        process_one_scene_papgt2uniscene(output_dir)
        print(f"[INFO] plannerGt 和 simOpenx 生成成功")
    except Exception as e:
        print(f"[ERROR] 生成失败: {e}")
        raise e
    
    print(f"\n[INFO] {'='*70}")
    print(f"[INFO] 多大case合并完成!")
    print(f"[INFO]   输出路径: {output_dir}")
    print(f"[INFO]   合并数量: {len(case_dirs)}")
    print(f"[INFO] {'='*70}\n")
    
    return output_dir


def auto_merge_all_cases_in_dir(root_dir: str, productline: str = "papgt_prelabel", keep_segments: bool = True) -> List[str]:
    """
    自动扫描并合并根目录下的所有大case
    
    工作流程:
    1. 扫描 root_dir 下的所有子目录
    2. 识别包含多个小case片段的大case目录
    3. 逐个合并大case
    
    Args:
        root_dir: 根目录路径 (如: /data/waic_world_model/)
        productline: 产品线配置
        keep_segments: 是否保留原始片段
        
    Returns:
        所有合并后的大case路径列表
        
    Examples:
        >>> auto_merge_all_cases_in_dir("/data/waic_world_model/")
        [
            "/data/waic_world_model/2025_07_20_15_17_26_pilotGtParser/merged/",
            "/data/waic_world_model/2025_07_20_12_13_04_pilotGtParser/merged/"
        ]
    """
    print(f"\n[INFO] {'='*70}")
    print(f"[INFO] 自动扫描并合并所有大case")
    print(f"[INFO]   根目录: {root_dir}")
    print(f"[INFO] {'='*70}\n")
    
    if not os.path.exists(root_dir):
        raise FileNotFoundError(f"根目录不存在: {root_dir}")
    
    # 查找所有可能的大case目录
    potential_case_dirs = [os.path.join(root_dir, d) for d in os.listdir(root_dir)
                          if os.path.isdir(os.path.join(root_dir, d))]
    
    # 过滤出包含小case片段的大case目录
    case_dirs_to_merge = []
    for case_dir in potential_case_dirs:
        segment_cases = find_segment_cases(case_dir)
        if segment_cases:
            case_dirs_to_merge.append(case_dir)
    
    if not case_dirs_to_merge:
        print(f"[WARNING] 未找到包含小case片段的大case目录")
        return []
    
    print(f"[INFO] 找到 {len(case_dirs_to_merge)} 个需要合并的大case:")
    for i, case_dir in enumerate(case_dirs_to_merge, 1):
        segment_count = len(find_segment_cases(case_dir))
        print(f"[INFO]   [{i}] {os.path.basename(case_dir)} (包含 {segment_count} 个片段)")
    
    # 逐个合并
    merged_paths = []
    for i, case_dir in enumerate(case_dirs_to_merge, 1):
        print(f"\n[INFO] [{i}/{len(case_dirs_to_merge)}] 处理: {os.path.basename(case_dir)}")
        
        try:
            merged_path = merge_segments_in_case(case_dir, productline, keep_segments)
            if merged_path:
                merged_paths.append(merged_path)
        except Exception as e:
            print(f"[ERROR] 合并失败: {e}")
            continue
    
    print(f"\n[INFO] {'='*70}")
    print(f"[INFO] 批量合并完成!")
    print(f"[INFO]   成功: {len(merged_paths)}/{len(case_dirs_to_merge)}")
    print(f"[INFO] {'='*70}\n")
    
    return merged_paths


if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(description='合并多片段场景数据')
    parser.add_argument('--mode', '-m', type=str, required=True,
                       choices=['single', 'multi', 'auto'],
                       help='合并模式: single(合并单个大case), multi(合并多个大case), auto(自动合并所有)')
    parser.add_argument('--input', '-i', type=str, nargs='+', required=True,
                       help='输入路径: single模式为大case目录, multi模式为多个大case目录列表, auto模式为根目录')
    parser.add_argument('--output', '-o', type=str, default=None,
                       help='输出目录 (仅multi模式需要)')
    parser.add_argument('--productline', '-p', type=str, default='papgt_prelabel',
                       help='产品线配置')
    parser.add_argument('--no-keep-segments', action='store_true',
                       help='不保留原始小case片段 (默认保留)')
    
    args = parser.parse_args()
    
    if args.mode == 'single':
        # 合并单个大case
        if len(args.input) != 1:
            parser.error("single 模式需要且仅需要一个输入目录")
        
        merge_segments_in_case(
            case_dir=args.input[0],
            productline=args.productline,
            keep_segments=not args.no_keep_segments
        )
    
    elif args.mode == 'multi':
        # 合并多个大case
        if not args.output:
            parser.error("multi 模式需要指定 --output 参数")
        
        merge_multiple_cases(
            case_dirs=args.input,
            output_dir=args.output,
            productline=args.productline
        )
    
    elif args.mode == 'auto':
        # 自动合并所有大case
        if len(args.input) != 1:
            parser.error("auto 模式需要且仅需要一个根目录")
        
        auto_merge_all_cases_in_dir(
            root_dir=args.input[0],
            productline=args.productline,
            keep_segments=not args.no_keep_segments
        )
