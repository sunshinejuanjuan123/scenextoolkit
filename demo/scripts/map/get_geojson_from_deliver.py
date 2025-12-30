import os
import sys
import tempfile
import json
from copy import deepcopy
import pandas as pd
import multiprocessing as mp
import tqdm
import boto3
from io import StringIO

# from scenextoolkit.config.common import CommonSettings
# from scenextoolkit.utils.aoss import WarpedClient
# from scenextoolkit.sceneconverter.papgt2uniscene.convert import parser_ego_state_fro_csv

from mapxtoolkit.utils.transform import Transform

def simple_parser_ego_state_fro_csv(csv_data: pd.DataFrame):
    """简化版的CSV解析，只提取经纬度信息用于轨迹可视化"""
    result = {}
    
    # 兼容不同的列名
    lat_col = None
    lon_col = None
    alt_col = None
    time_col = None
    
    columns = csv_data.columns.tolist()
    
    # 查找纬度列
    for col in ['lat(deg)', 'lat', 'latitude']:
        if col in columns:
            lat_col = col
            break
    
    # 查找经度列
    for col in ['log(deg)', 'lon(deg)', 'lon', 'longitude']:
        if col in columns:
            lon_col = col
            break
    
    # 查找高度列  
    for col in ['alt(m)', 'alt', 'altitude', 'height']:
        if col in columns:
            alt_col = col
            break
    
    # 查找时间列 - 优先使用 gps_time (Unix时间戳)，其次 gps_seconds (GPS秒)
    for col in ['gps_time', 'timestamp', 'time', 'gps_seconds']:
        if col in columns:
            time_col = col
            break
    
    if not all([lat_col, lon_col, time_col]):
        raise ValueError(f"Cannot find required columns. Available: {columns}")
    
    # GPS时间到Unix时间的转换常量
    GPS_TO_UNIX_OFFSET = 315964800 - 18  # GPS纪元到Unix纪元的秒差 - 闰秒
    
    for i in range(len(csv_data)):
        try:
            row = csv_data.iloc[i]
            
            # 获取时间戳
            time_value = row[time_col]
            
            # 判断时间列的格式
            if time_col == 'gps_time':
                # gps_time 可能是日期时间字符串或时间戳数字
                try:
                    # 尝试作为数字解析
                    time_float = float(time_value)
                    if time_float > 1e12:  # 毫秒级时间戳
                        timestamp = str(time_float / 1000.0)  # 转为秒
                    else:  # 秒级时间戳
                        timestamp = str(time_float)
                except (ValueError, TypeError):
                    # 作为日期时间字符串解析
                    # 假设CSV中的时间是UTC+8 (中国时间)，需要减去8小时转为UTC时间戳
                    dt = pd.to_datetime(time_value)
                    # pandas默认把它当作本地时间，转为UTC时间戳
                    # 由于CSV记录的是UTC+8时间，实际应该减去8小时
                    unix_seconds = dt.timestamp() - 8 * 3600
                    timestamp = str(unix_seconds)
            elif time_col == 'gps_seconds':
                # GPS秒，需要转换为Unix时间戳
                gps_seconds = float(time_value)
                unix_seconds = gps_seconds + GPS_TO_UNIX_OFFSET
                timestamp = str(unix_seconds)
            else:
                # 其他时间列，尝试作为时间戳
                try:
                    time_float = float(time_value)
                    timestamp = str(time_float)
                except:
                    # 尝试作为日期时间字符串
                    dt = pd.to_datetime(time_value)
                    timestamp = str(dt.timestamp())
            
            # 尝试解析坐标值，跳过无效行
            try:
                lon_val = float(row[lon_col])
                lat_val = float(row[lat_col])
                alt_val = float(row[alt_col]) if alt_col and pd.notna(row[alt_col]) else 0.0
            except (ValueError, TypeError):
                continue
            
            # 基本范围校验（经纬度合理范围）
            if not (-180 <= lon_val <= 180 and -90 <= lat_val <= 90):
                continue
            
            result[timestamp] = {
                "llh": [lon_val, lat_val, alt_val]  # GeoJSON格式: [经度, 纬度, 高度]
            }
        except Exception:
            continue
    
    return result

from mapxtoolkit.utils.transform import Transform

src_jsonl = sys.argv[1]
dst_geojson = sys.argv[2]

# 配置多个S3客户端
session = boto3.Session(profile_name='chen')

# 主AOSS endpoint (aoss-v2)
s3_client = session.client('s3', endpoint_url='http://aoss-v2.st-sh-01.sensecoreapi-oss.cn')

# ad_system_common 的endpoint (从aoss.conf获取)
s3_client_auto = boto3.client(
    's3',
    aws_access_key_id='45DJ69SBDGDFITJT9PCD',
    aws_secret_access_key='oiWI7NP3O3g1UOkEzuzJSZLWkBJpv2a5mcuShCRd',
    endpoint_url='http://auto-business.st-sh-01.sensecoreapi-oss.cn',
    region_name='cn-sh-01'
)


def normalize_s3_path(s3_path):
    """标准化 S3 路径，处理各种前缀格式"""
    # 移除 ad_system_common_auto: 等前缀
    if ':s3://' in s3_path:
        s3_path = s3_path.split(':s3://')[-1]
        s3_path = 's3://' + s3_path
    elif not s3_path.startswith('s3://'):
        s3_path = 's3://' + s3_path
    
    # 处理 s3://{bucket-name}/ 格式，移除花括号
    s3_path = s3_path.replace('s3://{', 's3://').replace('}/', '/')
    
    return s3_path


def get_s3_object(s3_path, use_auto_endpoint=False):
    """从 S3 读取对象"""
    s3_path = normalize_s3_path(s3_path)
    # 处理 s3:// 格式
    if s3_path.startswith('s3://'):
        s3_path = s3_path[5:]
    parts = s3_path.split('/', 1)
    bucket = parts[0]
    key = parts[1] if len(parts) > 1 else ''
    
    # 根据bucket选择客户端
    client = s3_client_auto if use_auto_endpoint or bucket.startswith('sdc') else s3_client
    
    print(f"[DEBUG] Reading S3: bucket={bucket}, key={key}, using auto_endpoint={use_auto_endpoint or bucket.startswith('sdc')}")
    response = client.get_object(Bucket=bucket, Key=key)
    return response['Body'].read()


def s3_object_exists(s3_path, use_auto_endpoint=False):
    """检查 S3 对象是否存在"""
    s3_path = normalize_s3_path(s3_path)
    if s3_path.startswith('s3://'):
        s3_path = s3_path[5:]
    parts = s3_path.split('/', 1)
    bucket = parts[0]
    key = parts[1] if len(parts) > 1 else ''
    
    # 根据bucket选择客户端
    client = s3_client_auto if use_auto_endpoint or bucket.startswith('sdc') else s3_client
    
    try:
        client.head_object(Bucket=bucket, Key=key)
        return True
    except:
        return False


# 读取输入文件（支持多种格式，自动识别三层嵌套结构）
def load_input_data(input_path):
    """
    加载输入数据，支持三种格式的自动识别：
    
    1. World Model格式（最外层）：S3路径列表
       例如: ["s3://.../pvb_pre_delivery.json", "s3://.../pvb_pre_delivery.json"]
       
    2. Delivery格式（中间层）：场景片段数组
       例如: [{"root": "", "anno": "...", "case_name": "...", ...}, {...}]
       
    3. 单个场景（最内层）：单个场景对象
       例如: {"root": "", "anno": "...", "case_name": "...", ...}
    
    支持本地文件和S3路径
    """
    clips = []
    
    print(f"[INFO] 正在读取输入文件: {input_path}")
    
    # 步骤1: 读取文件内容
    if input_path.startswith('ad_system_common') or input_path.startswith('s3://'):
        # 从 S3 读取
        use_auto = input_path.startswith('ad_system_common')
        content = get_s3_object(input_path, use_auto_endpoint=use_auto).decode('utf-8')
        print(f"[INFO] 从S3读取完成")
    else:
        # 从本地文件读取
        with open(input_path, 'r') as f:
            content = f.read()
        print(f"[INFO] 从本地文件读取完成")
    
    # 步骤2: 解析JSON内容
    try:
        data = json.loads(content)
    except json.JSONDecodeError:
        # JSONL 格式
        print(f"[INFO] 检测到JSONL格式，逐行解析")
        data = [json.loads(line) for line in content.strip().split('\n') if line.strip()]
    
    # 步骤3: 判断数据格式并处理
    if isinstance(data, dict):
        # 格式3: 单个场景对象
        print(f"[INFO] 格式: 单个场景对象")
        clips = [data]
        
    elif isinstance(data, list):
        if len(data) == 0:
            print(f"[WARN]   空数据")
            return []
        
        # 检查第一个元素的类型
        first_item = data[0]
        
        if isinstance(first_item, str):
            # 格式1: World Model格式 - S3路径列表
            if 'pvb_pre_delivery.json' in first_item or '.json' in first_item:
                print(f"[INFO] 格式: World Model格式（S3路径列表），共 {len(data)} 个路径")
                print(f"[INFO] 开始下载并展开 delivery 文件...")
                
                expanded_clips = []
                for idx, s3_path in enumerate(data, 1):
                    try:
                        print(f"[INFO]   [{idx}/{len(data)}] 下载: {s3_path}")
                        
                        # 下载delivery文件
                        use_auto = s3_path.startswith('ad_system_common') or 'sdc' in s3_path
                        delivery_content = get_s3_object(s3_path, use_auto_endpoint=use_auto).decode('utf-8')
                        delivery_data = json.loads(delivery_content)
                        
                        # delivery文件通常是场景片段数组
                        if isinstance(delivery_data, list):
                            expanded_clips.extend(delivery_data)
                            print(f"[INFO]     展开 {len(delivery_data)} 个场景片段")
                        elif isinstance(delivery_data, dict):
                            expanded_clips.append(delivery_data)
                            print(f"[INFO]     添加 1 个场景")
                        
                    except Exception as e:
                        print(f"[ERROR]   处理失败: {s3_path}")
                        print(f"[ERROR]      错误: {e}")
                        import traceback
                        traceback.print_exc()
                        continue
                
                clips = expanded_clips
                print(f"[INFO] World Model展开完成，共获得 {len(clips)} 个场景片段")
            else:
                print(f"[WARN]   未知的字符串数组格式")
                clips = []
                
        elif isinstance(first_item, dict):
            # 格式2: Delivery格式 - 场景片段数组
            # 通过检查字段来确认是场景对象
            if 'meta_json' in first_item or 'case_name' in first_item or 'anno' in first_item:
                print(f"[INFO] 格式: Delivery格式（场景片段数组），共 {len(data)} 个场景片段")
                clips = data
            else:
                print(f"[WARN]   未知的字典数组格式")
                clips = data
    
    print(f"[INFO] 最终处理结果: {len(clips)} 个场景片段待处理")
    return clips

clips = load_input_data(src_jsonl)

default_feature = {
    'type': 'Feature',
    'geometry': {
        'type': 'LineString',
        'coordinates': []
    },
    'properties': {
        "name": "default",
        "data-tag": {},
        "layer": "",
        "path": ""
    },
}


def single_clip_process(item: dict) -> dict:

    try:
        # 为每个进程创建独立的S3客户端（避免多进程冲突）
        session = boto3.Session(profile_name='chen')
        local_s3_client = session.client('s3', endpoint_url='http://aoss-v2.st-sh-01.sensecoreapi-oss.cn')
        local_s3_client_auto = boto3.client(
            's3',
            aws_access_key_id='45DJ69SBDGDFITJT9PCD',
            aws_secret_access_key='oiWI7NP3O3g1UOkEzuzJSZLWkBJpv2a5mcuShCRd',
            endpoint_url='http://auto-business.st-sh-01.sensecoreapi-oss.cn',
            region_name='cn-sh-01'
        )
        
        def local_get_s3_object(s3_path, use_auto_endpoint=False):
            """本地S3读取函数"""
            s3_path = normalize_s3_path(s3_path)
            if s3_path.startswith('s3://'):
                s3_path = s3_path[5:]
            parts = s3_path.split('/', 1)
            bucket = parts[0]
            key = parts[1] if len(parts) > 1 else ''
            client = local_s3_client_auto if use_auto_endpoint or bucket.startswith('sdc') else local_s3_client
            response = client.get_object(Bucket=bucket, Key=key)
            return response['Body'].read()
        
        def local_s3_object_exists(s3_path, use_auto_endpoint=False):
            """本地S3存在性检查函数"""
            s3_path = normalize_s3_path(s3_path)
            if s3_path.startswith('s3://'):
                s3_path = s3_path[5:]
            parts = s3_path.split('/', 1)
            bucket = parts[0]
            key = parts[1] if len(parts) > 1 else ''
            client = local_s3_client_auto if use_auto_endpoint or bucket.startswith('sdc') else local_s3_client
            try:
                client.head_object(Bucket=bucket, Key=key)
                return True
            except:
                return False
        
        # 初始化坐标转换工具
        tf = Transform()
        
        # 尝试多种方式获取 father_data_link
        parser_s3Path = None
        
        # 方法1: 从 data-tag.json 读取
        try:
            datatag_path = normalize_s3_path(item["meta_json"].replace("meta.json", "data-tag.json"))
            datatag_content = local_get_s3_object(datatag_path, use_auto_endpoint=True)
            datatag_json = json.loads(datatag_content)
            parser_s3Path = normalize_s3_path(datatag_json["father_data_link"])
            print(f"[INFO] Got path from data-tag.json")
        except Exception as e:
            print(f"[WARN] data-tag.json not found: {e}")
        
        # 方法2: 从 meta.json 读取
        if parser_s3Path is None:
            try:
                meta_path = normalize_s3_path(item["meta_json"])
                meta_content = local_get_s3_object(meta_path, use_auto_endpoint=True)
                meta_json = json.loads(meta_content)
                if "father_data_link" in meta_json:
                    parser_s3Path = normalize_s3_path(meta_json["father_data_link"])
                    print(f"[INFO] Got path from meta.json")
            except Exception as e:
                print(f"[WARN] meta.json reading failed: {e}")
        
        # 方法3: 从 item 的 root 字段获取
        if parser_s3Path is None and "root" in item:
            parser_s3Path = normalize_s3_path(item["root"])
            print(f"[INFO] Using root path from item")
        
        # 方法4: 从 meta_json 路径推断（去掉最后的 meta.json，假设数据在同级或上级）
        if parser_s3Path is None:
            # 从 meta_json 路径往上找
            meta_dir = '/'.join(item["meta_json"].split('/')[:-1])
            parser_s3Path = normalize_s3_path(meta_dir)
            print(f"[INFO] Inferred path from meta_json directory")
        
        if parser_s3Path is None:
            raise Exception("Cannot determine parser_s3Path from any method")
        
        parser_name = parser_s3Path.split("/")[-1]
        print(f"[DEBUG] Using parser path: {parser_s3Path}")

        # 检查并读取 CSV
        csv_path_bynav = parser_s3Path.rstrip('/') + "/ved/bynav_inspva.csv"
        csv_path_nav = parser_s3Path.rstrip('/') + "/ved/nav_inspva.csv"
        
        csv_content = None
        if local_s3_object_exists(csv_path_bynav, use_auto_endpoint=True):
            print(f"[INFO] Reading {csv_path_bynav}")
            csv_content = local_get_s3_object(csv_path_bynav, use_auto_endpoint=True)
        elif local_s3_object_exists(csv_path_nav, use_auto_endpoint=True):
            print(f"[INFO] Reading {csv_path_nav}")
            csv_content = local_get_s3_object(csv_path_nav, use_auto_endpoint=True)
        else:
            raise Exception(f"CSV file not found in {parser_s3Path}/ved/")
        
        csv_text = csv_content.decode('utf-8')
        
        # 检查是否误读成JSON/其他格式
        if csv_text.strip().startswith('{') or csv_text.strip().startswith('['):
            raise Exception(f"CSV file appears to be JSON format, not CSV")
        
        csv_iofile = StringIO(csv_text)
        
        # 增强CSV读取容错性 - 首先尝试自动检测分隔符
        try:
            # 先读取第一行检测分隔符
            first_line = csv_iofile.readline()
            csv_iofile.seek(0)
            
            # 检查第一行是否像CSV表头
            if 'gps' not in first_line.lower() and 'lat' not in first_line.lower() and 'lon' not in first_line.lower():
                print(f"[WARN] CSV第一行疑似不是表头: {first_line[:100]}")
            
            # 检测分隔符（Tab 或 逗号）
            if '\t' in first_line and first_line.count('\t') > first_line.count(','):
                sep = '\t'
            else:
                sep = ','
            
            csv_data = pd.read_csv(csv_iofile, sep=sep, on_bad_lines='skip')
            print(f"[INFO] CSV 分隔符: {repr(sep)}, 列数: {len(csv_data.columns)}, 前3列: {list(csv_data.columns[:3])}")
        except Exception as e:
            print(f"[WARN] CSV 读取失败: {e}, 尝试默认读取")
            csv_iofile.seek(0)
            csv_data = pd.read_csv(csv_iofile, on_bad_lines='skip', encoding='utf-8', encoding_errors='ignore')
        
        # 先解析全部数据，保留时间戳作为键
        ego_state_full = simple_parser_ego_state_fro_csv(csv_data)
        
        # 根据 start_ts 和 end_ts 过滤时间范围内的数据
        start_ts = item.get("start_ts")
        end_ts = item.get("end_ts")
        
        ego_state = ego_state_full  # 默认使用全部数据
        
        if start_ts is not None and end_ts is not None:
            print(f"[INFO] 目标时间范围: {start_ts} - {end_ts} (Unix毫秒时间戳)")
            
            # 根据时间戳键过滤（ego_state的键现在已经是Unix秒级时间戳）
            filtered_ego_state = {}
            for timestamp_str, data in ego_state_full.items():
                try:
                    # CSV中的时间戳现在已经是Unix秒
                    unix_seconds = float(timestamp_str)
                    unix_ms = int(unix_seconds * 1000)
                    
                    # 检查是否在时间范围内
                    if start_ts <= unix_ms <= end_ts:
                        filtered_ego_state[timestamp_str] = data
                        
                except (ValueError, TypeError):
                    continue
            
            if len(filtered_ego_state) > 0:
                ego_state = filtered_ego_state
                print(f"[INFO] 时间过滤成功: 保留 {len(ego_state)}/{len(ego_state_full)} 个点")
            else:
                print(f"[WARN] 时间范围内没有数据，使用全部 {len(ego_state_full)} 个点")
                # 打印调试信息
                sample_timestamps = list(ego_state_full.keys())[:3]
                sample_unix_ms = [int(float(ts) * 1000) for ts in sample_timestamps]
                print(f"[DEBUG] CSV前3个时间戳(秒): {sample_timestamps}")
                print(f"[DEBUG] 转换后Unix毫秒: {sample_unix_ms}")
                print(f"[DEBUG] 目标时间范围: {start_ts} - {end_ts}")

        feature = deepcopy(default_feature)
        
        # 从 anno 字段提取唯一的片段名称（带时间戳）
        # 格式: {case_name}_{pvb_pre_timestamp}
        # 例如: "2025_11_21_16_18_10_pvb_pre_1763713091727_1763713111727"
        case_name = item.get("case_name", "unknown")
        timestamp_part = parser_name  # 默认使用parser_name
        
        if "anno" in item and item["anno"]:
            try:
                anno_filename = item["anno"].split('/')[-1]  # 获取文件名
                timestamp_part = anno_filename.replace('.jsonl', '').replace('.json', '')  # 移除扩展名
            except:
                pass
        
        # 组合成最终名称：case_name + "_" + timestamp_part
        unique_name = f"{case_name}_{timestamp_part}"
        
        feature['properties']['name'] = unique_name
        
        # 构建 data-tag 对象，包含所有相关字段
        feature['properties']['data-tag'] = {
            "root": item.get("root", ""),
            "anno": item.get("anno", item.get("anno_backflow", "")),
            "case_name": item.get("case_name", ""),
            "frame_num": item.get("frame_num", 0),
            "video_path": item.get("video_path", ""),
            "video_url": item.get("video_url", ""),
            "meta_json": item.get("meta_json", ""),
            "start_ts": item.get("start_ts"),
            "end_ts": item.get("end_ts")
        }
        
        feature['properties']['layer'] = f"layer-{parser_name}"
        feature['properties']['path'] = ""
        
        # 添加坐标点，动态降采样
        # 目标: 每个轨迹保留50-200个点（取决于原始点数）
        sorted_timestamps = sorted(ego_state.keys())
        total_points = len(sorted_timestamps)
        
        # 计算采样间隔
        if total_points <= 200:
            # 数据点少，全部保留
            step = 1
        elif total_points <= 1000:
            # 中等数据量，降采样到100-200点
            step = max(1, total_points // 150)
        else:
            # 大数据量，降采样到200点左右
            step = max(1, total_points // 200)
        
        print(f"[INFO] 坐标点数: {total_points}, 采样间隔: {step}, 输出点数: ~{total_points // step}")
        
        for timestamp in sorted_timestamps[::step]:
            coord = ego_state[timestamp]["llh"]
            # WGS84转GCJ-02坐标系（中国地图偏移校正）
            gcj_coord = tf.WGS2GCJ(coord)
            # 格式化坐标精度为7位小数
            formatted_coord = [
                round(gcj_coord[0], 7),  # 经度
                round(gcj_coord[1], 7),  # 纬度
                round(gcj_coord[2], 1) if len(gcj_coord) > 2 else 0.0  # 高度
            ]
            feature['geometry']['coordinates'].append(formatted_coord)

        return feature

    except Exception as e:
        print(f"[ERROR] Failed to process item: {e}")
        import traceback
        traceback.print_exc()
        return None


# 使用较小的进程池避免S3连接过多
pool = mp.Pool(4)  # 从16降到4,减少并发压力
features = []

try:
    for feature in tqdm.tqdm(pool.imap_unordered(single_clip_process, clips),
                             total=len(clips),
                             desc='Processing files'):
        if feature is not None:
            features.append(feature)
except KeyboardInterrupt:
    print(f"\n[WARN]   用户中断，已处理 {len(features)}/{len(clips)} 个片段")
finally:
    pool.terminate()  # 强制终止所有进程
    pool.join()

# 按 case_name 分组 features
from collections import defaultdict
grouped_features = defaultdict(list)

for feature in features:
    case_name = feature['properties']['data-tag'].get('case_name', 'unknown')
    grouped_features[case_name].append(feature)

# 构建多个 FeatureCollection（按 case_name 分组）
feature_collections = []
for case_name, case_features in sorted(grouped_features.items()):
    feature_collection = {
        'type': 'FeatureCollection',
        'name': case_name,
        'crs': {
            'type': 'name',
            'properties': {
                'name': 'urn:ogc:def:crs:OGC:1.3:CRS84'
            }
        },
        'features': case_features
    }
    feature_collections.append(feature_collection)

    print(f"\n[INFO] 共 {len(features)} 个轨迹，来自 {len(feature_collections)} 个case")
for fc in feature_collections:
    print(f"  - {fc['name']}: {len(fc['features'])} 个轨迹")

# 始终输出标准的FeatureCollection格式（QGIS兼容）
# 将所有轨迹合并到一个FeatureCollection中
output_data = {
    'type': 'FeatureCollection',
    'name': f'Combined_{len(feature_collections)}_cases',
    'crs': {
        'type': 'name',
        'properties': {
            'name': 'urn:ogc:def:crs:OGC:1.3:CRS84'
        }
    },
    'features': features  # 所有轨迹放在一起
}

with open(dst_geojson, 'w') as f:
    json.dump(output_data, f, indent=2, ensure_ascii=False)
