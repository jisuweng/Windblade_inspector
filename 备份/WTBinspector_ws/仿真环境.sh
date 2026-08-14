#!/bin/bash
# 确保用 bash 执行（不是 sh）
if [ -z "$BASH_VERSION" ]; then
    exec bash "$0" "$@"
fi

# PX4 Launch 文件选择执行脚本 - 按钮式选择版本

LAUNCH_DIR="$HOME/PX4_Firmware/launch"
LAUNCH_FILES=()
selected_file=""

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
BOLD='\033[1m'
NC='\033[0m' # No Color

# 执行 launch 文件
execute_launch() {
    clear
    echo -e "${GREEN}✅ 已选择: $selected_file${NC}"
    echo -e "${BLUE}${BOLD}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
    echo -e "${YELLOW}▶️  执行: roslaunch px4 $selected_file${NC}"
    echo -e "${BLUE}${BOLD}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
    echo ""
    
    # 执行 launch 文件
    if command -v roslaunch &> /dev/null; then
        roslaunch px4 "$selected_file"
    else
        echo -e "${RED}❌ roslaunch 命令未找到，请确保 ROS 已安装并 sourced${NC}"
        exit 1
    fi
}

# Zenity 列表选择（使用鼠标点击）
create_zenity_menu() {
    # 构建参数列表：交替的 文件名 和 "file"
    local zenity_args=("--list" "--title=🚀 PX4 Launch 文件选择器" "--text=选择要执行的 launch 文件（点击选择）" "--column=序号" "--column=Launch 文件名" "--print-column=2" "--width=600" "--height=500")
    
    local i=1
    for file in "${LAUNCH_FILES[@]}"; do
        zenity_args+=("$i" "$file")
        ((i++))
    done
    
    # 显示菜单并获取选择（获取第二列：文件名）
    selected_file=$(zenity "${zenity_args[@]}" 2>/dev/null)
    
    if [ -z "$selected_file" ]; then
        echo -e "${YELLOW}用户取消选择${NC}"
        exit 0
    fi
    
    execute_launch
}

# KDialog 列表选择（KDE 桌面环境）
create_kdialog_menu() {
    # 构建参数列表
    local items=()
    local i=1
    for file in "${LAUNCH_FILES[@]}"; do
        items+=("$i" "$file" "off")
        ((i++))
    done
    
    # 显示菜单
    selected_index=$(kdialog --radiolist "选择要执行的 launch 文件:" "${items[@]}" 2>/dev/null)
    
    if [ -z "$selected_index" ]; then
        echo -e "${YELLOW}用户取消选择${NC}"
        exit 0
    fi
    
    selected_file="${LAUNCH_FILES[$((selected_index-1))]}"
    execute_launch
}

# Whiptail 菜单版本（终端菜单，使用箭头键但有按钮显示）
create_whiptail_menu() {
    # 构建菜单项数组
    local menu_items=()
    local i=1
    for file in "${LAUNCH_FILES[@]}"; do
        menu_items+=("$i" "$file")
        ((i++))
    done
    
    # 显示菜单
    local selected=$(whiptail --title "🚀 PX4 Launch 文件选择器" \
        --menu "选择要执行的 launch 文件 (使用 ↑↓ 键导航, Enter 选择)" \
        30 80 20 \
        "${menu_items[@]}" \
        2>&1 >/dev/tty)
    
    if [ -z "$selected" ]; then
        echo -e "${YELLOW}用户取消选择${NC}"
        exit 0
    fi
    
    selected_file="${LAUNCH_FILES[$((selected-1))]}"
    execute_launch
}

# Dialog 菜单版本
create_dialog_menu() {
    # 构建菜单项数组
    local menu_items=()
    local i=1
    for file in "${LAUNCH_FILES[@]}"; do
        menu_items+=("$i" "$file")
        ((i++))
    done
    
    # 显示菜单
    local selected=$(dialog --title "🚀 PX4 Launch 文件选择器" \
        --menu "选择要执行的 launch 文件" \
        30 80 20 \
        "${menu_items[@]}" \
        2>&1 >/dev/tty)
    
    if [ -z "$selected" ]; then
        echo -e "${YELLOW}用户取消选择${NC}"
        exit 0
    fi
    
    selected_file="${LAUNCH_FILES[$((selected-1))]}"
    execute_launch
}

# 简单交互式菜单版本（仅作为最后的回退方案）
create_simple_menu() {
    local selected_index=0
    local total=${#LAUNCH_FILES[@]}
    local visible_lines=15
    local scroll_pos=0
    
    while true; do
        clear
        
        # 显示标题
        echo -e "${BLUE}${BOLD}════════════════════════════════════════════════════════════${NC}"
        echo -e "${BLUE}${BOLD}🚀 PX4 Launch 文件选择器${NC}"
        echo -e "${BLUE}${BOLD}════════════════════════════════════════════════════════════${NC}"
        echo -e "${CYAN}使用 ↑/↓ 键或 j/k 导航，Enter 选择，q 退出${NC}"
        echo -e "${BLUE}${BOLD}════════════════════════════════════════════════════════════${NC}"
        echo ""
        
        # 计算滚动位置
        if [ $selected_index -lt $scroll_pos ]; then
            scroll_pos=$selected_index
        elif [ $selected_index -ge $((scroll_pos + visible_lines)) ]; then
            scroll_pos=$((selected_index - visible_lines + 1))
        fi
        
        # 显示文件列表
        local i
        for i in $(seq 0 $((total - 1))); do
            if [ $i -ge $scroll_pos ] && [ $i -lt $((scroll_pos + visible_lines)) ]; then
                if [ $i -eq $selected_index ]; then
                    # 高亮当前选择
                    echo -e "${GREEN}${BOLD}▶ $((i+1)):  ${LAUNCH_FILES[$i]}${NC}"
                else
                    echo -e "  $((i+1)):  ${LAUNCH_FILES[$i]}"
                fi
            fi
        done
        
        # 显示进度
        echo ""
        echo -e "${CYAN}[$((selected_index+1))/$total]${NC}"
        
        # 获取用户输入
        read -rsn1 key
        
        case "$key" in
            $'\x1b')  # ESC 序列
                read -rsn2 key
                case "$key" in
                    '[A')  # 上箭头
                        [ $selected_index -gt 0 ] && ((selected_index--))
                        ;;
                    '[B')  # 下箭头
                        [ $selected_index -lt $((total-1)) ] && ((selected_index++))
                        ;;
                esac
                ;;
            'k')  # Vim 快捷键
                [ $selected_index -gt 0 ] && ((selected_index--))
                ;;
            'j')
                [ $selected_index -lt $((total-1)) ] && ((selected_index++))
                ;;
            'q'|'Q')
                echo -e "${YELLOW}退出${NC}"
                exit 0
                ;;
            '')  # Enter
                selected_file="${LAUNCH_FILES[$selected_index]}"
                execute_launch
                ;;
        esac
    done
}

# ============================================================================
# 主程序开始
# ============================================================================

# 检查目录是否存在
if [ ! -d "$LAUNCH_DIR" ]; then
    echo -e "${RED}❌ 目录不存在: $LAUNCH_DIR${NC}"
    exit 1
fi

# 搜索 launch 文件（递归查找所有子目录）
echo -e "${BLUE}🔍 正在递归搜索 $LAUNCH_DIR 及其子目录中的 .launch 文件...${NC}"

# 使用 find 递归查找所有 .launch 文件
while IFS= read -r -d '' file; do
    # 获取相对于 LAUNCH_DIR 的路径
    relative_path="${file#$LAUNCH_DIR/}"
    LAUNCH_FILES+=("$relative_path")
done < <(find "$LAUNCH_DIR" -type f -name "*.launch" -print0)

# 排序
IFS=$'\n' LAUNCH_FILES=($(sort <<<"${LAUNCH_FILES[*]}")); unset IFS

if [ ${#LAUNCH_FILES[@]} -eq 0 ]; then
    echo -e "${RED}❌ 未找到任何 .launch 文件${NC}"
    exit 1
fi

echo -e "${GREEN}✅ 找到 ${#LAUNCH_FILES[@]} 个 launch 文件${NC}"

# 检查可用的 GUI 工具并选择最优的
echo ""
if command -v zenity &> /dev/null; then
    echo -e "${GREEN}✅ 使用 Zenity（鼠标点击选择）${NC}"
    create_zenity_menu
elif command -v kdialog &> /dev/null; then
    echo -e "${GREEN}✅ 使用 KDialog（KDE 菜单）${NC}"
    create_kdialog_menu
elif command -v whiptail &> /dev/null; then
    echo -e "${GREEN}✅ 使用 Whiptail（终端菜单）${NC}"
    create_whiptail_menu
elif command -v dialog &> /dev/null; then
    echo -e "${GREEN}✅ 使用 Dialog（终端菜单）${NC}"
    create_dialog_menu
else
    echo -e "${YELLOW}⚠️  未找到 GUI 工具，使用简单菜单${NC}"
    echo -e "${YELLOW}💡 建议安装: sudo apt install zenity${NC}"
    create_simple_menu
fi
