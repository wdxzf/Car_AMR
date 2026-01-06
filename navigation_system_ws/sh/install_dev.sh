# ============================================
#如果将来同时插 多个 CP210x
# 查看 serial：udevadm info -a -n /dev/ttyUSB0 | grep serial
# 如果看到：ATTRS{serial}=="0002"
# 那规则应改成：ATTRS{serial}=="0002"
# chmod +x install_dev.sh ./install_dev.sh
# ============================================


#!/bin/bash
set -e

echo "==> 安装机器人设备 udev 规则（底盘 + 手柄）"

############################################
# 1. 底盘串口（CP210x）
############################################
CHASSIS_RULE="/etc/udev/rules.d/99-chassis-serial.rules"

sudo tee ${CHASSIS_RULE} > /dev/null << 'EOF'
# 底盘串口（CP210x）
SUBSYSTEM=="tty", \
ATTRS{idVendor}=="10c4", \
ATTRS{idProduct}=="ea60", \
SYMLINK+="chassis_serial", \
GROUP="dialout", \
MODE="0666"
EOF

############################################
# 2. 手柄（Joystick）
############################################
JOY_RULE="/etc/udev/rules.d/99-joystick.rules"

sudo tee ${JOY_RULE} > /dev/null << 'EOF'
# 手柄（Sony / 第三方手柄模拟）
SUBSYSTEM=="input", \
ATTRS{idVendor}=="054c", \
ATTRS{idProduct}=="09cc", \
SYMLINK+="teleop_joystick", \
MODE="0666"
EOF

############################################
# 3. 重新加载 udev
############################################
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "==> 完成"
echo "请重新插拔："
echo "  - USB 串口"
echo "  - 手柄"
