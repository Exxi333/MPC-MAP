for trial = 1:100
    fprintf('=== Trial %d ===\n', trial);
    close all; clearvars -except trial; clc;
    run('main.m');   
    % If we win, then we stop the script
    if contains(evalc('main'), 'You WIN')
        disp('Úspěch na trialu!'); break;
    end
    pause(1);
end