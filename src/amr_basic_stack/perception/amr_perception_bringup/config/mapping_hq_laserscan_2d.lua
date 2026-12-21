-- Replay of historical HQ mapping bags recorded with LaserScan only.
include "mapping_hq_2d.lua"

options.num_laser_scans = 2
options.num_point_clouds = 0

return options
