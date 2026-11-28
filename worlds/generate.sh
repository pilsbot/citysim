#!/bin/sh
# Regenerate the Fortress worlds from the Classic simple_city.world.
cd "$(dirname "$0")/.."
T=tools/classic_to_fortress.py
python3 -I $T worlds/simple_city.world fuel_models.json worlds/simple_city.sdf --step 0.002
python3 -I $T worlds/simple_city.world fuel_models.json worlds/simple_city_block.sdf --step 0.001 --crop -60 -30 30 30
