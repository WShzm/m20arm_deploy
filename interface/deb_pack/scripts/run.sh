#!/bin/bash
cd /home/ysc/dros/m20arm_deploy/bin
sleep 12
chrt 90 taskset -c 4,5,6,7 ./m20arm_deploy
