map_name = 'maps/indoor_3.txt';

if strcmp(map_name, 'maps/indoor_1.txt')
    start_position = [1, 1, pi/2];
elseif strcmp(map_name, 'maps/indoor_2.txt')
    start_position = [1, 1, pi/2];
elseif strcmp(map_name, 'maps/indoor_3.txt')
    start_position = [0.5, 0.5, pi/2];
else
    start_position = [1.5, 1.5, 0];
end
