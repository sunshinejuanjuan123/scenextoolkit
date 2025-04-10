# ffmpeg -framerate 10 -pattern_type glob -i $1/"*.png" -c:v libx264 -crf 0 -preset veryslow -pix_fmt yuv420p output_lossless.mp4
# ffmpeg -i output_lossless.mp4 -vf scale=1920:1080:flags=lanczos -c:v libx264 -profile:v high -level 4.2 -crf 18 -preset veryslow -pix_fmt yuv420p -c:a copy output_1080p.mp4

#!/bin/bash

# 默认输入路径为当前目录，默认输出文件名为 output_1080p.mp4
INPUT_DIR=${1:-"."}
OUTPUT_FILE=${2:-"output_1080p.mp4"}

TMP_FILE="output_lossless.mp4"
LIST_FILE="image_list.txt"

echo "查找 PNG 和 JPG 文件..."
# 创建图像文件列表（按名字排序）
find "$INPUT_DIR" \( -iname "*.png" -o -iname "*.jpg" -o -iname "*.jpeg" \) \
  -printf "file '%p'\n" | sort > "$LIST_FILE"

# 检查是否找到图片
if [ ! -s "$LIST_FILE" ]; then
  echo "未找到 PNG 或 JPG 图片。"
  rm -f "$LIST_FILE"
  exit 1
fi

echo "生成无损视频中..."
ffmpeg -f concat -safe 0 -r 10 -i "$LIST_FILE" \
  -c:v libx264 -crf 0 -preset veryslow -pix_fmt yuv420p "$TMP_FILE" -y

if [ $? -ne 0 ]; then
  echo "无损视频生成失败。"
  rm -f "$LIST_FILE"
  exit 1
fi

echo "生成压缩 1080p 视频中..."
ffmpeg -i "$TMP_FILE" -vf scale=1920:1080:flags=lanczos \
  -c:v libx264 -profile:v high -level 4.2 -crf 18 -preset veryslow \
  -pix_fmt yuv420p -c:a copy "$OUTPUT_FILE" -y

if [ $? -eq 0 ]; then
  echo "生成成功，清理临时文件..."
  rm -f "$TMP_FILE" "$LIST_FILE"
else
  echo "压缩失败，保留中间文件和列表。"
  exit 1
fi
