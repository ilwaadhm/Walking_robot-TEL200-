
% Be sure to download MathWorks Navigation Toolbox 
% on Get Add-Ons in home

% and also have the KillianMap.mat innstalled in the same folder

%% Step 1: Load Map
load('KillianMap.mat', 'house');
map = binaryOccupancyMap(house, 1);

inflatedmap = copy(map);
inflate(inflatedmap, 4.5);

figure('Name', 'Robot Navigation', 'Position', [100, 100, 800, 400]);

%% Step 2: Generate RoadMap
prm = mobileRobotPRM;
prm.NumNodes = 50;
prm.ConnectionDistance = 80;
prm.Map = map;

%% Step 3: Query the PRM method
mapData = occupancyMatrix(inflatedmap);
[freeRow, freeColumn] = find(mapData == 0);
FreeSquareNum = numel(freeColumn); % counts how many free square there are to be used

pathCount = 0;
maxPaths = 15; % This is the number of path

while pathCount < maxPaths
    idxStart = randi(FreeSquareNum);
    idxEnd = randi(FreeSquareNum);

    startGrid = [freeRow(idxStart), freeColumn(idxStart)];
    endGrid = [freeRow(idxEnd), freeColumn(idxEnd)];

    % The location we are using in  the binary map
    startLocation = grid2world(inflatedmap, startGrid);
    endLocation = grid2world(inflatedmap, endGrid);


    prm.NumNodes = 50;
    prm.ConnectionDistance = 80;
    update(prm);

    path = findpath(prm, startLocation, endLocation);

    attempt = 0;
    maxAttempts = 40; 
    % Should not be a smaller number under 20, 
    % I have not checked it out but 40 is a safe
    % number and not too large

%% Building a possible path
    while isempty(path) && attempt < maxAttempts
        prm.NumNodes = prm.NumNodes + 20;

        show(prm)
        title(['Trying Path ' num2str(pathCount + 1)]);
        
        %marking start and end
        hold on;
        plot(startLocation(1), startLocation(2), 'g*', 'MarkerSize', 5, 'LineWidth', 2);
        plot(endLocation(1), endLocation(2), 'r*', 'MarkerSize', 5, 'LineWidth', 2);
        hold off;
        
        % Following the task description 'House is of size 3,97 x 5,98 m.'
        xticks = get(gca, 'XTick');
        yticks = get(gca, 'YTick');
        set(gca, 'XTickLabel', compose('%.2f', xticks * 0.01)); % m
        set(gca, 'YTickLabel', compose('%.2f', yticks * 0.01)); % m
        xlabel('X [meter]');
        ylabel('Y [meter]');


        path = findpath(prm, startLocation, endLocation);
        attempt = attempt + 1;
        pause(0.2);
    end
   
    %% (if): Show final path
    if ~isempty(path) %I think i could have compressed my code
        % little bitt more but i like the idea of showing you first the
        % progress on the PRM working and then either making a path o
        pathCount = pathCount + 1;
        disp(['Finding path ', num2str(pathCount)]);
        
        figHandles{pathCount} = figure('Visible', 'off');
        show(prm);
        title(['Path ' num2str(pathCount)]);

        hold on;
        plot(path(:,1), path(:,2), 'r-', 'LineWidth', 2);
        plot(startLocation(1), startLocation(2), 'g*', 'MarkerSize', 5, 'LineWidth', 2);
        plot(endLocation(1), endLocation(2), 'r*', 'MarkerSize', 5, 'LineWidth', 2);
        hold off;

        xticks = get(gca, 'XTick');
        yticks = get(gca, 'YTick');
        set(gca, 'XTickLabel', compose('%.2f', xticks * 0.01)); % m
        set(gca, 'YTickLabel', compose('%.2f', yticks * 0.01)); % m
        xlabel('X [meter]');
        ylabel('Y [meter]');

        % Record frame from visible main figure
        figure(1);
        show(prm);
        hold on;
        plot(path(:,1), path(:,2), 'r-', 'LineWidth', 2);
        plot(startLocation(1), startLocation(2), 'g*', 'MarkerSize', 5, 'LineWidth', 2);
        plot(endLocation(1), endLocation(2), 'r*', 'MarkerSize', 5, 'LineWidth', 2);
        hold off;
        title(['Final Path ' num2str(pathCount)]);

        xticks = get(gca, 'XTick');
        yticks = get(gca, 'YTick');
        set(gca, 'XTickLabel', compose('%.2f', xticks * 0.01)); % m
        set(gca, 'YTickLabel', compose('%.2f', yticks * 0.01)); % m
        xlabel('X [meter]');
        ylabel('Y [meter]');

        pause(0.5);

    %% (else): happens when the attempt >= maxAttempts
    else % in python """ Text """
        disp(['Failed to find path between Start: (', ...
              num2str(startLocation(1)), ', ', num2str(startLocation(2)), ...
              ') and End: (', ...
              num2str(endLocation(1)), ', ', num2str(endLocation(2)), ')']);
    end
end

%% Plot all saved PRM maps
figure('Name', 'All PRM Maps');
for i = 1:pathCount
    subplot(ceil(sqrt(pathCount)), ceil(sqrt(pathCount)), i);
    axOld = get(figHandles{i}, 'Children');
    copyobj(allchild(axOld), gca);
    title(['Path ' num2str(i)]);
end