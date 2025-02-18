import base64
import copy
import glob
import json
import requests
import os
import json
import shutil
import random
import tqdm
import pandas as pd

import subprocess
import time
import traceback

URLS = {
    "test_version": "http://0.0.0.0:8080",
}
SYSTEM_PROMPT = "<|im_start|>system\n You are sensetime algo engineer named Sensechat, a useful and unharmful AI assistant.<|im_end|>\n"
USER_START = "<|im_start|>user\n"
ASSISTANT_START = "<|im_start|>assistant\n"
IM_END = "<|im_end|>\n"
IMG_TAG = "<img></img>\n"


def encode_image_to_base64(image_path):
    with open(image_path, "rb") as f:
        return base64.b64encode(f.read()).decode("utf-8")


def build_query(version, messages):
    query = SYSTEM_PROMPT
    images = []
    for message in messages:
        query += (USER_START)
        img_cnt = len(message["user"]["images"])
        for i in range(img_cnt):
            query += (
                f"Frame{i+1}:"
                + IMG_TAG + '\n'
            )
        query += (
            message["user"]["question"]
            + IM_END
        )
        for user_img in message["user"]["images"]:
            images.append({"type": "base64", "data": user_img})
        if "bot" in message:
            query += ASSISTANT_START + message["bot"] + IM_END

    query += ASSISTANT_START
    # print(query)
    play_load = {
        "inputs": query,
        "parameters": {
            "temperature": 0.5,
            "top_k": 20,
            "top_p": 0.25,
            "repetition_penalty": 1.05,
            "max_new_tokens": 1024,
            "stop_sequences": ["<|im_end|>"],
        },
        "multimodal_params": {"images": images},
    }
    headers = {"Content-Type": "application/json"}
    response = requests.post(URLS[version], headers=headers, data=json.dumps(play_load))
    response = response.json()
    if isinstance(response, list):
        return response[0]['generated_text']
    return response["generated_text"][0]


def match_query(image_folder_path, query_version='test_version', num_images=None):
    image_extensions = ('*.jpg', '*.jpeg', '*.png', '*.gif', '*.bmp', '*.tiff')
    image_files = []
    message = {}
    user_message = {
        # "question": "请描述一下下面的场景的天气，环境，大概时间，描述你观察到的一切，可以详细一点",
        "question": """请先找到图中中心的交通参与者，其为主要交通参与者，根据以下提示不需要解释，返回字典来描述图中场景：
                    {
                        "有交通参与者": "不确定",  # 是、否、不确定
                        "只有一个交通参与者": "不确定",  # 是、否、不确定
                        "主要交通参与者被其他交通参与者遮挡": "不确定",  # 是、否、不确定
                        "主要交通参与者完整出现在视野内": "不确定",  # 是、否、不确定
                        "主要交通参与者清晰": "不确定",  # 是、否、不确定
                        "主要交通参与者前轮在视野内": "不确定",  # 是、否、不确定
                        "主要交通参与者后轮在视野内": "不确定",  # 是、否、不确定
                        "主要交通参与者最主要的颜色": "未知",  # 未知、红色、白色、黑色、绿色、蓝色、黄色、灰色、紫色
                        "主要交通参与者类型": "未知",  # 未知、小型车、卡车、公交车、非机动车、行人、其他
                    }
                    """
    }

    for extension in image_extensions:
        image_files.extend(glob.glob(os.path.join(image_folder_path, extension)))

    # image_files = sorted(image_files)

    random.shuffle(image_files)
    if not num_images is None:
        image_files = image_files[:num_images]

    results = []
    for image_file in image_files:
        print(image_file)
        user_message['images'] = [encode_image_to_base64(image_file)]
        message['user'] = user_message

        result = build_query(query_version, [message])
        result = json.loads(result)
        result["image"] = image_file
        print(result)
        try:
            results.append(result)
        except:
            print("Format error")

    return results


def eval_folder(image_folder, report_root, num_images=None):
    """
    Evaluate all images in a folder
    """
    report_file = os.path.join(report_root, os.path.basename(image_folder) + ".json")
    p = subprocess.Popen("exec " + "ssh -L 0.0.0.0:8080:localhost:8080 CCIVLM", stdin=subprocess.PIPE, stdout=subprocess.PIPE, shell=True)
    time.sleep(1)
    try:
        results = match_query(image_folder, num_images=num_images)
        with open(report_file, "w") as f:
            json.dump(results, f)

    except BaseException as e:
        traceback.print_exception(type(e), e, e.__traceback__)
    finally:
        p.kill()


def eval_folders(image_folders, report_root, num_images=None):
    """
    Evaluate all images in a folder
    """
    p = subprocess.Popen("exec " + "ssh -L 0.0.0.0:8080:localhost:8080 CCIVLM", stdin=subprocess.PIPE, stdout=subprocess.PIPE, shell=True)
    time.sleep(1)

    try:
        results = []
        for image_folder_name in os.listdir(image_folders):
            image_folder = os.path.join(image_folders, image_folder_name)
            print(image_folder_name)
            result = match_query(image_folder, num_images=num_images)
            df = pd.DataFrame(result)
            df.to_csv(os.path.join(report_root, os.path.basename(image_folder) + ".csv"))
            results.append(df)
        pd.DataFrame(results).to_csv(os.path.join(report_root, "all.csv"))
        # with open(report_file, "w") as f:
        #     json.dump(results, f, ensure_ascii=False)
    except BaseException as e:
        traceback.print_exception(type(e), e, e.__traceback__)
    finally:
        p.kill()


if __name__ == '__main__':

    import sys

    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('-i', '--image-folder', type=str, default='/data/pvbconverter_ue/batch_metric/2024_07_05_15_10_35_pilotGtParser/pvbGt/cameras/rear_camera')
    parser.add_argument('-n', '--num-images', type=int, default=10)
    parser.add_argument('-s', '--is-single', action='store_true')
    args = parser.parse_args()

    # p = subprocess.Popen("exec " + "ssh -L 0.0.0.0:8080:localhost:8080 CCIVLM", stdin=subprocess.PIPE, stdout=subprocess.PIPE, shell=True)
    # time.sleep(1)
    # try:
    #     match_query(image_folder)
    # except BaseException as e:
    #     traceback.print_exception(type(e), e, e.__traceback__)
    # finally:
    #     p.kill()

    if args.is_single:
        eval_folder(args.image_folder, '/data/vehicles_report', num_images=args.num_images)
    else:
        eval_folders(args.image_folder, '/data/vehicles_report', 10)
