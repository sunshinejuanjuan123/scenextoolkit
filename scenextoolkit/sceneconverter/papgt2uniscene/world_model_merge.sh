#!/bin/bash
# 完整合并 数据 的所有场景片段
# 
# 流程:
#   步骤1: 合并每个大case的片段 (生成 merged/)
#   步骤2: 将所有大case合并为一个最终场景
#
# 使用方法:
#   bash world_model_merge.sh

set -e

# ============================================
# 配置区域
# ============================================

# 输入和输出目录
# INPUT_DIR="/data/world_model_clip/test15"
# OUTPUT_DIR="/data/world_model_clip/test15_merged"
cd 

INPUT_DIR="/mnt/iag/zhangjiahao1/case_product/world_cut_lingang_new_v2/test9_lingang_slam_pose"
OUTPUT_DIR="/mnt/iag/zhangjiahao1/case_product/world_cut_lingang_new_v2/test9_lingang_slam_pose_merged"
                                        
# 工作目录
WORK_DIR="/mnt/iag/zhangjiahao1/trellis_ws/scenextoolkitsdk"

# 产品线配置
PRODUCTLINE="papgt_prelabel"

# 颜色
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
BLUE='\033[0;34m'
NC='\033[0m'

# ============================================
# 步骤1: 合并每个大case的片段
# ============================================

echo "=========================================="
echo -e "${GREEN}步骤1/2: 合并每个大case的片段${NC}"
echo "=========================================="
echo ""

cd "$WORK_DIR"

# 检查输入目录
if [ ! -d "$INPUT_DIR" ]; then
    echo -e "${RED}错误: 输入目录不存在: $INPUT_DIR${NC}"
    exit 1
fi

# 统计大case数量
TOTAL_CASES=$(ls -d "$INPUT_DIR"/2025_*/ 2>/dev/null | wc -l)

if [ $TOTAL_CASES -eq 0 ]; then
    echo -e "${RED}错误: 未找到任何case目录${NC}"
    exit 1
fi

echo -e "${GREEN}发现 $TOTAL_CASES 个大case:${NC}"
ls -d "$INPUT_DIR"/2025_*/ | while read case_dir; do
    case_name=$(basename "$case_dir")
    segment_count=$(find "$case_dir" -maxdepth 1 -type d -name "*_pre_*" 2>/dev/null | wc -l)
    echo "   - $case_name ($segment_count 个片段)"
done
echo ""

# 计数器
CURRENT=0
SUCCESS=0
FAILED=0
SKIPPED=0

# 遍历所有大case目录
for case_dir in "$INPUT_DIR"/2025_*/; do
    CURRENT=$((CURRENT + 1))
    case_name=$(basename "$case_dir")
    
    echo "[$CURRENT/$TOTAL_CASES] 处理: $case_name"
    
    # 检查merged目录是否已存在
    if [ -d "$case_dir/merged" ]; then
        echo "   merged目录已存在，跳过"
        SKIPPED=$((SKIPPED + 1))
        echo ""
        continue
    fi
    
    # 检查是否有小片段需要合并
    segment_count=$(find "$case_dir" -maxdepth 1 -type d -name "*_pre_*" 2>/dev/null | wc -l)
    
    if [ $segment_count -eq 0 ]; then
        echo "   未找到小片段，跳过"
        FAILED=$((FAILED + 1))
        echo ""
        continue
    fi
    
    echo "   发现 $segment_count 个小片段，开始合并..."
    
    # 执行合并
    START_TIME=$(date +%s)
    
    if timeout 600 python -m scenextoolkit.sceneconverter.papgt2uniscene.merge_segments \
        --mode single \
        --input "$case_dir" \
        --productline "$PRODUCTLINE" 2>&1 | tee "/tmp/merge_${case_name}.log" | grep -E "(INFO|ERROR|WARNING)" | tail -20; then
        
        END_TIME=$(date +%s)
        DURATION=$((END_TIME - START_TIME))
        
        echo "   合并成功 (耗时: ${DURATION}秒)"
        SUCCESS=$((SUCCESS + 1))
        
        # 验证输出
        if [ -f "$case_dir/merged/pvbGt/gt.jsonl" ]; then
            frame_count=$(wc -l < "$case_dir/merged/pvbGt/gt.jsonl")
            echo "   帧数: $frame_count"
        fi
    else
        echo "   合并失败，查看日志: /tmp/merge_${case_name}.log"
        FAILED=$((FAILED + 1))
    fi
    
    echo ""
done

echo ""
echo "步骤1统计:"
echo "   - 总计: $TOTAL_CASES 个大case"
echo "   - 成功: $SUCCESS 个"
echo "   - 跳过: $SKIPPED 个 (已有merged)"
echo "   - 失败: $FAILED 个"
echo ""

if [ $FAILED -gt 0 ] && [ $SUCCESS -eq 0 ]; then
    echo -e "${RED}所有case都合并失败，终止操作${NC}"
    exit 1
fi

if [ $FAILED -gt 0 ]; then
    echo -e "${YELLOW}有 $FAILED 个case合并失败${NC}"
    read -p "是否继续合并最终场景? (y/n): " -n 1 -r
    echo ""
    if [[ ! $REPLY =~ ^[Yy]$ ]]; then
        echo "终止操作"
        exit 1
    fi
    echo ""
fi

# ============================================
# 步骤2: 合并所有大case为一个最终场景
# ============================================

echo "=========================================="
echo -e "${YELLOW}步骤2/2: 合并所有大case为最终场景${NC}"
echo "=========================================="
echo ""

# 收集所有merged目录
MERGED_DIRS=$(find "$INPUT_DIR" -type d -name "merged" 2>/dev/null | sort)
MERGED_COUNT=$(echo "$MERGED_DIRS" | grep -c "merged" 2>/dev/null || echo 0)

# 修复：如果 MERGED_DIRS 为空，MERGED_COUNT 应该是 0
if [ -z "$MERGED_DIRS" ]; then
    MERGED_COUNT=0
fi

if [ "$MERGED_COUNT" -eq 0 ]; then
    echo -e "${RED}错误: 未找到任何merged目录${NC}"
    exit 1
fi

echo -e "${GREEN}找到 $MERGED_COUNT 个已合并的大case:${NC}"
while IFS= read -r merged_dir; do
    if [ -n "$merged_dir" ]; then
        parent=$(dirname "$merged_dir")
        case_name=$(basename "$parent")
        if [ -f "$merged_dir/pvbGt/gt.jsonl" ]; then
            frame_count=$(wc -l < "$merged_dir/pvbGt/gt.jsonl")
            echo "   - $case_name ($frame_count 帧)"
        else
            echo "   - $case_name (无gt.jsonl)"
        fi
    fi
done <<< "$MERGED_DIRS"
echo ""

# 检查是否已有输出
if [ -d "$OUTPUT_DIR" ]; then
    echo -e "${YELLOW}检测到已存在的输出目录: $OUTPUT_DIR${NC}"
    if [ -f "$OUTPUT_DIR/pvbGt/gt.jsonl" ]; then
        EXISTING_LINES=$(wc -l < "$OUTPUT_DIR/pvbGt/gt.jsonl")
        echo "   现有数据: $EXISTING_LINES 帧"
    fi
    read -p "是否删除并重新合并? (y/n): " -n 1 -r
    echo ""
    if [[ $REPLY =~ ^[Yy]$ ]]; then
        echo -e "${YELLOW}删除现有输出...${NC}"
        rm -rf "$OUTPUT_DIR"
    else
        echo -e "${GREEN}保留现有数据，操作完成${NC}"
        exit 0
    fi
    echo ""
fi

# 构建输入参数 (所有merged目录)
INPUT_ARGS=()
while IFS= read -r merged_dir; do
    if [ -n "$merged_dir" ]; then
        INPUT_ARGS+=("$merged_dir")
    fi
done <<< "$MERGED_DIRS"

echo -e "${YELLOW}开始最终合并...（可能需要几分钟）${NC}"
echo ""
echo "DEBUG: 准备合并以下目录:"
printf '   %s\n' "${INPUT_ARGS[@]}"
echo ""

START_TIME=$(date +%s)

if python -m scenextoolkit.sceneconverter.papgt2uniscene.merge_segments \
    --mode multi \
    --input "${INPUT_ARGS[@]}" \
    --output "$OUTPUT_DIR" \
    --productline "$PRODUCTLINE" 2>&1 | tee "/tmp/final_merge_特色条.log" | grep -E "(INFO|ERROR|WARNING)" | tail -30; then
    
    END_TIME=$(date +%s)
    DURATION=$((END_TIME - START_TIME))
    
    echo ""
    echo -e "${GREEN}最终合并成功！ 耗时: $((DURATION / 60))分$((DURATION % 60))秒${NC}"
    echo ""
    
    # 显示输出统计
    if [ -f "$OUTPUT_DIR/pvbGt/gt.jsonl" ]; then
        TOTAL_FRAMES=$(wc -l < "$OUTPUT_DIR/pvbGt/gt.jsonl")
        GT_SIZE=$(du -h "$OUTPUT_DIR/pvbGt/gt.jsonl" | cut -f1)
        echo "最终输出统计:"
        echo "   gt.jsonl: $TOTAL_FRAMES 帧, $GT_SIZE"
    fi
    
    if [ -d "$OUTPUT_DIR/plannerGt" ]; then
        PLANNER_FILES=$(find "$OUTPUT_DIR/plannerGt" -type f 2>/dev/null | wc -l)
        echo "   plannerGt: $PLANNER_FILES 个文件"
    fi
    
    if [ -d "$OUTPUT_DIR/simOpenx" ]; then
        SIMOPEN_FILES=$(find "$OUTPUT_DIR/simOpenx" -type f 2>/dev/null | wc -l)
        echo "   simOpenx: $SIMOPEN_FILES 个文件"
    fi
    
    if [ -d "$OUTPUT_DIR/pvbGt/camera" ]; then
        CAMERA_FILES=$(find "$OUTPUT_DIR/pvbGt/camera" -type f 2>/dev/null | wc -l)
        echo "   camera: $CAMERA_FILES 个文件"
    fi
    
    OUTPUT_SIZE=$(du -sh "$OUTPUT_DIR" 2>/dev/null | cut -f1)
    echo "   总大小: $OUTPUT_SIZE"
    
else
    echo ""
    echo -e "${RED}最终合并失败，查看日志: /tmp/final_merge_test15.log${NC}"
    exit 1
fi

echo ""
echo "=========================================="
echo -e "${GREEN}全部完成！${NC}"
echo "=========================================="
echo ""
echo "输出目录结构:"
tree -L 2 "$OUTPUT_DIR" 2>/dev/null || ls -lah "$OUTPUT_DIR"
echo ""
echo "输出路径: $OUTPUT_DIR"
echo "日志文件: /tmp/final_merge_test15.log"
echo ""
