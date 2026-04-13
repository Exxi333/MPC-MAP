function [measurement] = compute_lidar_measurement(map, pose, lidar_config)

MAX_RANGE  = 20;
measurement = ones(1, length(lidar_config)) * MAX_RANGE;
ray_origin  = pose(1:2);
walls       = map.walls;

for i = 1:length(lidar_config)
    direction     = pose(3) + lidar_config(i);
    intersections = ray_cast(ray_origin, walls, direction);

    if ~isempty(intersections)
        dists          = sqrt(sum((intersections - ray_origin).^2, 2));
        measurement(i) = min(min(dists), MAX_RANGE);
    end
end

end
