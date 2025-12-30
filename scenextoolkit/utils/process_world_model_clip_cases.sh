#!/bin/bash
# 该脚本文件指用来处理 下游渲染需要的文件夹
#  下游需要的文件夹内容："simOpenx" "log" "plannerGt" "pilotGtParser"


# ============ 配置区域 ============
# 源目录和目标目录（在这里修改）
SOURCE_DIR="/mnt/iag/zhangjiahao1/case_product/world_cut_lingang_new_v2"
TARGET_DIR="/mnt/iag/zhangjiahao1/case_product/world_cut_lingang_new_v2_edit"

# 指定处理的test目录（留空表示处理所有test目录）
# 例如: SPECIFIC_TEST="test5" 只处理test5
SPECIFIC_TEST="case19"

# 需要复制的文件夹列表
FOLDERS_TO_COPY=("simOpenx" "log" "plannerGt" "pilotGtParser")
# ==================================

# 创建目标目录
mkdir -p "$TARGET_DIR"

echo "开始处理 world_model_clip_case 目录..."
echo "源目录: $SOURCE_DIR"
echo "目标目录: $TARGET_DIR"
if [ -n "$SPECIFIC_TEST" ]; then
    echo "指定处理: $SPECIFIC_TEST"
fi
echo "需要复制的文件夹: ${FOLDERS_TO_COPY[@]}"
echo "========================================"

# 确定要处理的test目录
if [ -n "$SPECIFIC_TEST" ]; then
    # 只处理指定的test目录
    test_dirs=("$SOURCE_DIR/$SPECIFIC_TEST")
else
    # 处理所有test目录
    test_dirs=("$SOURCE_DIR"/test*)
fi

# 遍历test目录
for test_dir in "${test_dirs[@]}"; do
    if [ ! -d "$test_dir" ]; then
        continue
    fi
    
    test_name=$(basename "$test_dir")
    echo ""
    echo "处理 $test_name ..."
    
    # 提取数字，例如从test5提取5
    test_num=$(echo "$test_name" | grep -oP '\d+')
    
    # 创建对应的case目录
    case_dir="$TARGET_DIR/case${test_num}"
    mkdir -p "$case_dir"
    
    # 查找所有包含pre的目录，按目录名中的时间戳（_pre_后的数字）排序
    mapfile -t pre_dirs < <(
        find "$test_dir" -type d -name "*pre*" | while read -r line; do
            timestamp=$(echo "$line" | grep -oP '_pre_\K\d+' | head -1)
            echo "$timestamp $line"
        done | sort -n | cut -d' ' -f2-
    )

    
    # 统计找到的pre目录数量
    pre_count=${#pre_dirs[@]}
    echo "  找到 $pre_count 个包含'pre'的目录"
    
    if [ $pre_count -eq 0 ]; then
        echo "  跳过（没有找到包含'pre'的目录）"
        continue
    fi
    
    # 处理每个pre目录
    counter=1
    for pre_dir in "${pre_dirs[@]}"; do
        echo "  [$counter/$pre_count] 处理: $(basename "$pre_dir")"
        
        # 创建目标case子目录
        case_subdir="$case_dir/case${test_num}_${counter}"
        mkdir -p "$case_subdir"
        
        # 复制指定的文件夹
        for folder in "${FOLDERS_TO_COPY[@]}"; do
            source_folder="$pre_dir/$folder"
            if [ -d "$source_folder" ]; then
                echo "     复制 $folder"
                cp -r "$source_folder" "$case_subdir/"
            else
                echo "     跳过 $folder (不存在)"
            fi
        done
        
        echo "    完成: case${test_num}_${counter}"
        ((counter++))
    done
    
    echo "  $test_name 处理完成，共生成 $((counter-1)) 个case"
    echo "----------------------------------------"
done

echo ""
echo "========================================"
echo "全部处理完成！"
echo "结果保存在: $TARGET_DIR"
echo "========================================"
