-- Field auto parking (GUI mode 6): local SLAM only.
-- Global pose-graph optimization moves map->odom in 0.2-0.8 m steps (Dec 1 field log),
-- which a moving vehicle cannot follow. With it disabled the parking frame stays fixed
-- for the short run; the two_structure_test field guard stops if map->odom still moves.
include "reference_imu_optional.lua"
POSE_GRAPH.optimize_every_n_nodes = 0
return options
