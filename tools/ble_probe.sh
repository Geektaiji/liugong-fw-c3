#!/usr/bin/env bash
# 从笔记本直接连板子：先扫到设备，再连、列 GATT（可选打开 notify 抓包）。
ADDR=${1:-10:20:BA:AD:B2:A2}
{
  echo "power on"
  sleep 1
  echo "scan on"
  sleep 10
  echo "scan off"
  sleep 1
  echo "connect $ADDR"
  sleep 5
  echo "menu gatt"
  sleep 1
  echo "list-attributes"
  sleep 2
  echo "back"
  sleep 1
} | timeout 70 bluetoothctl 2>&1 | grep -viE "Agent registered|^$" | tail -50
