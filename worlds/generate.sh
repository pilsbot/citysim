#!/bin/sh
# Regenerate the Fortress worlds from the Classic simple_city.world.
cd "$(dirname "$0")/.."
T=tools/classic_to_fortress.py
python3 -I $T worlds/simple_city.world fuel_models.json worlds/simple_city.sdf \
  --name citysim --step 0.002 --no-shadows
python3 -I $T worlds/simple_city.world fuel_models.json worlds/simple_city_block.sdf \
  --name citysim_block --step 0.002 --crop -60 -30 30 30
