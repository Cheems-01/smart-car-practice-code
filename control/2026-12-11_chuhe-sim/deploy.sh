#!/bin/sh
# ChuheControl 一键部署：交叉编译 -> 传到板子 -> 在板子上运行
# 用法: ./deploy.sh [参数...]    例如 ./deploy.sh --sim  或  ./deploy.sh --menu
set -e
BOARD=root@10.247.42.71
KEY="$HOME/.ssh/loong_board"
SSHOPT="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR"
APP=chuhe_loongarch

echo "[1/3] 交叉编译 (static)"
make $APP CXXFLAGS='-std=c++11 -O2 -Icode -static' > /tmp/build.log 2>&1 || { cat /tmp/build.log; exit 1; }
file $APP | sed 's/^/      /'

echo "[2/3] 传到板子 $BOARD"
scp -q -i "$KEY" $SSHOPT $APP "$BOARD:/root/"

echo "[3/3] 在板子上运行: $APP $*"
ssh -i "$KEY" $SSHOPT "$BOARD" "chmod +x /root/$APP && cd /root && ./$APP $*"