#!/bin/bash
# ---------------------------------------------------------------
# SLAM全维度诊断工具（终极版）
# 功能覆盖：
#   - 系统环境检查
#   - 传感器数据质量分析
#   - TF树完整性验证
#   - 节点状态监控
#   - 资源使用统计
#   - 自定义话题专项检查
#   - 自动生成Markdown报告
# ---------------------------------------------------------------

# 初始化设置
LOG_FILE="slam_diagnostic_$(date +%Y%m%d_%H%M%S).log"
REPORT_FILE="slam_report_$(date +%Y%m%d_%H%M%S).md"
COLOR_RED='\033[1;31m'
COLOR_GREEN='\033[1;32m'
COLOR_YELLOW='\033[1;33m'
COLOR_NC='\033[0m'

# 创建日志目录（如果不存在）
mkdir -p "$(dirname "$LOG_FILE")"

# 日志函数
log() {
    echo -e "${COLOR_YELLOW}[DIAG]${COLOR_NC} $1"
    echo "[$(date +'%Y-%m-%d %H:%M:%S')] $1" >> "$LOG_FILE"
}

fail() {
    echo -e "${COLOR_RED}[FAIL]${COLOR_NC} $1"
    echo "[$(date +'%Y-%m-%d %H:%M:%S')] ERROR: $1" >> "$LOG_FILE"
}

success() {
    echo -e "${COLOR_GREEN}[OK]${COLOR_NC} $1"
    echo "[$(date +'%Y-%m-%d %H:%M:%S')] SUCCESS: $1" >> "$LOG_FILE"
}

# ==================== 1. 系统检查 ====================
log "===== 系统环境检查 ====="
# ROS2环境检测
if ! source /opt/ros/${ROS_DISTRO:-humble}/setup.bash 2>/dev/null; then
    fail "ROS2环境加载失败"
    ROS_STATUS="❌ 未加载"
else
    success "ROS2环境就绪: $(ros2 version | head -1)"
    ROS_STATUS="✅ $(ros2 version | head -1)"
fi

# ==================== 2. 传感器检查 ====================
log "===== 传感器数据检查 ====="
# 自动检测雷达话题
LIDAR_TOPIC=$(ros2 topic list | grep -m1 -E "scan|livox|lidar|points")
if [ -z "$LIDAR_TOPIC" ]; then
    fail "未检测到激光雷达话题"
    LIDAR_STATUS="❌ 未检测到"
else
    success "激光雷达话题: $LIDAR_TOPIC"
    LIDAR_STATUS="✅ $LIDAR_TOPIC"
    
    # 点云质量检查
    if [[ "$LIDAR_TOPIC" == *"points"* ]]; then
        PC_FIELDS=$(ros2 interface show sensor_msgs/msg/PointCloud2 | grep "float32" | wc -l)
        if [ "$PC_FIELDS" -lt 3 ]; then
            fail "点云字段缺失"
            PC_STATUS="❌ 字段缺失（$PC_FIELDS/3）"
        else
            success "点云结构完整（$PC_FIELDS字段）"
            PC_STATUS="✅ 结构完整（$PC_FIELDS字段）"
        fi
    fi
fi

# ==================== 3. 话题专项检查 ====================
log "===== 关键话题深度检查 ====="
TARGET_TOPICS=(
    "/Odometry" "/cloud_registered" "/lidar_odometry" 
    "/registered_scan" "/terrain_map" "/terrain_map_ext" 
    "/obstacle_scan" "/map" "/livox/imu" "/livox/lidar"
)

# 初始化话题状态数组
declare -A TOPIC_STATUS=()

for topic in "${TARGET_TOPICS[@]}"; do
    if ros2 topic list | grep -q "$topic"; then
        success "$topic 存在"
        TOPIC_STATUS["$topic"]="✅"
        
        # 特殊检查逻辑
        case $topic in
            */Odometry|*/lidar_odometry)
                POSITION=$(ros2 topic echo "$topic" --field pose.pose.position --no-arr --once 2>/dev/null || echo "无法获取位姿")
                TOPIC_STATUS["$topic"]+=" 位姿: $POSITION"
                ;;
            */livox/imu)
                ANGULAR_VEL=$(ros2 topic echo "$topic" --field angular_velocity --no-arr --once 2>/dev/null || echo "无法获取角速度")
                TOPIC_STATUS["$topic"]+=" 角速度: $ANGULAR_VEL"
                ;;
            */map|*/terrain_map*)
                WIDTH=$(ros2 topic echo "$topic" --field info.width --no-arr --once 2>/dev/null || echo "无法获取尺寸")
                TOPIC_STATUS["$topic"]+=" 宽度: $WIDTH"
                ;;
        esac
    else
        echo -e "  ${COLOR_YELLOW}[WARN]${COLOR_NC} $topic 未激活"
        TOPIC_STATUS["$topic"]="❌"
    fi
done

# ==================== 4. TF树检查 ====================
log "===== TF树验证 ====="
timeout 20 ros2 run tf2_tools view_frames.py
if [ -f "frames.pdf" ]; then
    success "TF树可视化完成"
    TF_STATUS="✅ 完整"
    TF_LINKS=""
    
    # 验证关键链路
    REQUIRED_LINKS=("map->odom" "odom->base_link" "base_link->livox")
    for link in "${REQUIRED_LINKS[@]}"; do
        if grep -q "$link" frames.gv; then
            success "  $link 存在"
            TF_LINKS+="- $link: ✅\n"
        else
            fail "  $link 缺失"
            TF_LINKS+="- $link: ❌\n"
            TF_STATUS="⚠️ 不完整"
        fi
    done
else
    fail "TF树生成失败"
    TF_STATUS="❌ 生成失败"
fi

# ==================== 5. 节点检查 ====================
log "===== 节点健康检查 ====="
CRITICAL_NODES=("slam_toolbox" "livox_ros_driver2" "pointcloud_to_laserscan")
declare -A NODE_STATUS=()

for node in "${CRITICAL_NODES[@]}"; do
    if ros2 node list | grep -q "$node"; then
        status=$(ros2 lifecycle list "/$node" 2>/dev/null | grep "active")
        if [ -n "$status" ]; then
            success "$node 运行正常 ($status)"
            NODE_STATUS["$node"]="✅ $status"
        else
            fail "$node 未激活"
            NODE_STATUS["$node"]="❌ 未激活"
        fi
    else
        fail "$node 未运行"
        NODE_STATUS["$node"]="❌ 未运行"
    fi
done

# ==================== 6. 系统资源 ====================
log "===== 资源监控 ====="
CPU_USAGE=$(top -bn1 | grep "Cpu(s)" | awk '{print $2 + $4}')
MEM_USAGE=$(free -m | awk '/Mem/{printf "%.1f%%", $3/$2 * 100}')

if [ $(echo "$CPU_USAGE > 90" | bc) -eq 1 ]; then
    fail "CPU过载 ($CPU_USAGE%)"
    CPU_STATUS="❌ $CPU_USAGE% (过载)"
else
    success "CPU正常 ($CPU_USAGE%)"
    CPU_STATUS="✅ $CPU_USAGE%"
fi

if [ $(echo "${MEM_USAGE%\%} > 85" | bc) -eq 1 ]; then
    fail "内存不足 ($MEM_USAGE)"
    MEM_STATUS="❌ $MEM_USAGE (不足)"
else
    success "内存充足 ($MEM_USAGE)"
    MEM_STATUS="✅ $MEM_USAGE"
fi

# ==================== 7. 生成Markdown报告 ====================
log "===== 生成诊断报告 ====="
cat > "$REPORT_FILE" <<- EOM
# SLAM系统诊断报告

## 1. 系统概览
| **项目**         | **状态**               |
|------------------|------------------------|
| 诊断时间        | $(date)               |
| ROS2环境        | $ROS_STATUS           |
| 激光雷达        | $LIDAR_STATUS         |
| 点云质量        | $PC_STATUS            |
| TF树完整性      | $TF_STATUS            |

## 2. 资源状态
| **资源类型** | **使用率** | **状态**     |
|--------------|------------|--------------|
| CPU         | $CPU_USAGE% | $( [[ "$CPU_STATUS" == ✅* ]] && echo "🟢" || echo "🔴" ) |
| 内存        | $MEM_USAGE | $( [[ "$MEM_STATUS" == ✅* ]] && echo "🟢" || echo "🔴" ) |

## 3. 节点状态
$(for node in "${!NODE_STATUS[@]}"; do
echo "- **$node**: ${NODE_STATUS[$node]}"
done)

## 4. 话题状态
$(for topic in "${!TOPIC_STATUS[@]}"; do
echo "- **$topic**: ${TOPIC_STATUS[$topic]}"
done)

## 5. TF树结构
\`\`\`mermaid
$(if [ -f "frames.gv" ]; then
    grep -A 10 "digraph" frames.gv
else
    echo "graph TD"
    echo "    A[TF树生成失败]"
fi)
\`\`\`

## 6. 问题汇总
$(grep "FAIL" "$LOG_FILE" | sed 's/.*FAIL/- 🔴 /' | sort -u)

## 7. 优化建议
$(if [[ "$CPU_STATUS" == ❌* ]]; then
echo "- 降低SLAM算法复杂度 (\`max_iterations\`参数)"
fi
if [[ "$MEM_STATUS" == ❌* ]]; then
echo "- 减少地图分辨率或关闭非必要节点"
fi
if [[ "$TF_STATUS" == *❌* ]]; then
echo "- 添加缺失的静态TF: \`ros2 run tf2_ros static_transform_publisher ...\`"
fi)

---

**诊断日志**: \`$LOG_FILE\`
EOM

# 移动生成的TF树文件到日志目录
mv frames.* "$(dirname "$LOG_FILE")" 2>/dev/null

echo -e "\n${COLOR_GREEN}====== 诊断完成 ======${COLOR_NC}"
echo -e "日志文件: ${COLOR_YELLOW}$LOG_FILE${COLOR_NC}"
echo -e "Markdown报告: ${COLOR_YELLOW}$REPORT_FILE${COLOR_NC}"