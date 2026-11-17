#!/bin/bash
cd /home/ysc/dros/cm1_deploy/bin
sleep 12
chrt 90 taskset -c 4,5,6,7 ./cm1_deploy
