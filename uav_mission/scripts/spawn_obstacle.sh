#!/usr/bin/env bash
WORLD=${1:-iris_runway}
X=${2:-6.5}
Y=${3:-0.4}
gz service -s /world/${WORLD}/create \
  --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 \
  --req "sdf: '<sdf version=\"1.9\"><model name=\"dyn_obstacle\"><static>true</static>
  <pose>${X} ${Y} 1.0 0 0 0</pose><link name=\"l\">
  <collision name=\"c\"><geometry><box><size>0.8 0.8 3</size></box></geometry></collision>
  <visual name=\"v\"><geometry><box><size>0.8 0.8 3</size></box></geometry>
  <material><ambient>1 0 0 1</ambient></material></visual></link></model></sdf>'"
