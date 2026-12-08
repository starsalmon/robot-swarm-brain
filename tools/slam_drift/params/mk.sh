#!/bin/bash
# Build A/B slam_toolbox param variants from the live mapper params. usage: tools/slam_drift/params/mk.sh
cd "$(dirname "$0")"; B=../../../maps/lidar/mapper_params_online_async.yaml
v() { n=$1; shift; cp $B $n.yaml; for kv in "$@"; do k=${kv%%=*}; val=${kv#*=}; sed -i -E "s#^([[:space:]]+$k:)[[:space:]]*[^#]*#\1 $val   #" $n.yaml; done; }
v ang1 angle_variance_penalty=1.0 coarse_search_angle_offset=0.349
v noloop do_loop_closing=false
v strict loop_match_minimum_response_coarse=0.5 loop_match_minimum_response_fine=0.6 loop_search_maximum_distance=2.0 loop_match_minimum_chain_size=15
v travel3 minimum_travel_distance=0.3 minimum_travel_heading=0.3
v ang1strict angle_variance_penalty=1.0 coarse_search_angle_offset=0.349 loop_match_minimum_response_coarse=0.5 loop_match_minimum_response_fine=0.6 loop_search_maximum_distance=2.0 loop_match_minimum_chain_size=15
