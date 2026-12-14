%% VL53L5CX Spatial Heatmaps
% Reads an original measurement .txt or .csv file.
% Calculates:
%   1. Temporal median distance for each zone.
%   2. Percentage of frames reporting below 1500 mm.
%
% Expected header:
% position,frame,time_ms,r0c0,r0c1,...,r7c7

%% 1. Select the measurement file

[file, folder] = uigetfile( ...
    {'*.txt;*.csv', 'Measurement files (*.txt, *.csv)'}, ...
    'Select a VL53L5CX spatial measurement file');

if isequal(file, 0)
    return
end

filePath = fullfile(folder, file);

%% 2. Find the measurement section

lines = strtrim(readlines(filePath));

headerIndex = find(startsWith( ...
    lines, "position,frame,time_ms,"));

assert(numel(headerIndex) == 1, ...
    ['Select a file containing exactly one spatial recording ' ...
     'with the position,frame,time_ms header.']);

headers = strtrim(split(lines(headerIndex), ','));

% Read the lines after the header
body = lines(headerIndex + 1:end);

% Stop before CSV_END, when present
endIndex = find(body == "CSV_END", 1);

if ~isempty(endIndex)
    body = body(1:endIndex - 1);
end

% Select rows containing a position, frame number, and timestamp
rowPattern = '^[^,]+,\s*\d+\s*,\s*\d+\s*,';

isMeasurement = ~cellfun(@isempty, ...
    regexp(cellstr(body), rowPattern, 'once'));

dataLines = body(isMeasurement);

assert(~isempty(dataLines), ...
    'No spatial measurement rows were found.');

% Split the comma-separated rows
parts = strtrim(split(dataLines, ','));

assert(size(parts, 2) == numel(headers), ...
    'The measurement rows do not match the CSV header.');

% Check that the recording contains one position
loggedPositions = unique(lower(parts(:, 1)));

assert(numel(loggedPositions) == 1, ...
    'The file contains multiple positions. Select one recording.');

% Check for repeated frame numbers
frameNumbers = str2double(parts(:, 2));

assert(numel(unique(frameNumbers)) == numel(frameNumbers), ...
    'Repeated frame numbers were found. Check the recording.');

%% 3. Extract all 64 zones in the correct order

nFrames = size(parts, 1);
distances = zeros(nFrames, 64);

for r = 0:7
    for c = 0:7
        zoneName = sprintf('r%dc%d', r, c);

        columnIndex = find(strcmpi(headers, zoneName));

        assert(numel(columnIndex) == 1, ...
            'Missing or repeated zone column: %s', zoneName);

        zoneIndex = r * 8 + c + 1;

        distances(:, zoneIndex) = ...
            str2double(parts(:, columnIndex));
    end
end

assert(all(isfinite(distances(:))) && all(distances(:) > 0), ...
    ['The recording contains missing, nonnumeric, or nonpositive ' ...
     'zone distances. Check those readings before proceeding.']);

%% 4. Ask for the obstacle position

positionNames = { ...
    'Baseline', ...
    'Far left', ...
    'Left', ...
    'Centre left', ...
    'Centre', ...
    'Centre right', ...
    'Right', ...
    'Far right'};

positionKeys = { ...
    'baseline', ...
    'farleft', ...
    'left', ...
    'centreleft', ...
    'centre', ...
    'centreright', ...
    'right', ...
    'farright'};

% Normalize the position label in the file
loggedKey = lower(char(loggedPositions(1)));
loggedKey = strrep(loggedKey, 'center', 'centre');
loggedKey = regexprep(loggedKey, '[\s_-]', '');

% Preselect the position recorded in the file
defaultIndex = find(strcmp(positionKeys, loggedKey), 1);

if isempty(defaultIndex)
    defaultIndex = 1;
end

[selectedIndex, confirmed] = listdlg( ...
    'PromptString', 'Which position does this recording represent?', ...
    'SelectionMode', 'single', ...
    'ListString', positionNames, ...
    'InitialValue', defaultIndex, ...
    'ListSize', [250 200], ...
    'Name', 'Obstacle position');

if ~confirmed
    return
end

positionName = positionNames{selectedIndex};
positionKey = positionKeys{selectedIndex};

% Avoid assigning an incorrect position to the recording
assert(strcmp(positionKey, loggedKey), ...
    'Selected position does not match the file label "%s".', ...
    char(loggedPositions(1)));

%% 5. Calculate the heatmap values

foregroundThreshold = 1500;  % Millimetres

% Median across the recorded frames for each zone
zoneMedians = median(distances, 1);

% Percentage of frames below the foreground threshold
nearReadings = distances < foregroundThreshold;
zoneNearPercentages = mean(nearReadings, 1) * 100;

% Convert the zone vectors to 8-by-8 matrices
% Transpose preserves the row order of the recorded zones.
M = reshape(zoneMedians, 8, 8).';
P = reshape(zoneNearPercentages, 8, 8).';

%% 6. Set colours and fixed scales

% Distance: yellow for nearer surfaces, blue for farther surfaces
distanceColours = interp1([0 0.5 1], ...
    [1.00 0.80 0.25; ...
     1.00 1.00 1.00; ...
     0.35 0.70 0.90], ...
    linspace(0, 1, 256));

% Near response: white at 0%, blue at 100%
frequencyColours = interp1([0 1], ...
    [1.00 1.00 1.00; ...
     0.25 0.65 0.85], ...
    linspace(0, 1, 256));

data = {M, P};
maps = {distanceColours, frequencyColours};

% Use the same scales for every position
limits = {[900 2100], [0 100]};

titles = { ...
    sprintf('%s - Median distance', ...
        positionName), ...
    sprintf('%s - Near response', ...
        positionName)};

units = {'Median distance (mm)', 'Near response (%)'};
formats = {'%.1f', '%.0f%%'};

% Zone border appearance
borderColour = [0.30 0.30 0.30];
borderWidth = 0.7;

%% 7. Create the figure

fig = figure( ...
    'Color', 'w', ...
    'Name', [positionName ' - VL53L5CX heatmaps'], ...
    'NumberTitle', 'off', ...
    'Units', 'centimeters', ...
    'Position', [2 2 32 16]);

for k = 1:2
    ax = subplot(1, 2, k);

    % Display the heatmap
    imagesc(ax, 0:7, 0:7, data{k}, limits{k});

    % Keep each zone square
    axis(ax, 'image');

    % Draw borders around all zones
    for edge = -0.5:1:7.5
        % Vertical borders
        line(ax, [edge edge], [-0.5 7.5], ...
            'Color', borderColour, ...
            'LineWidth', borderWidth);

        % Horizontal borders
        line(ax, [-0.5 7.5], [edge edge], ...
            'Color', borderColour, ...
            'LineWidth', borderWidth);
    end

    % Keep the complete grid visible
    xlim(ax, [-0.5 7.5]);
    ylim(ax, [-0.5 7.5]);

    % Row 0 remains at the top
    set(ax, ...
        'XTick', 0:7, ...
        'YTick', 0:7, ...
        'YDir', 'reverse', ...
        'FontName', 'Times New Roman', ...
        'FontSize', 13, ...
        'TickLength', [0 0], ...
        'Box', 'on');

    xlabel(ax, 'Sensor zone column', ...
        'FontSize', 14, ...
        'FontName', 'Times New Roman');

    ylabel(ax, 'Sensor zone row', ...
        'FontSize', 14, ...
        'FontName', 'Times New Roman');

    title(ax, titles{k}, ...
        'FontSize', 14, ...
        'FontName', 'Times New Roman', ...
        'FontWeight', 'bold');

    % Apply the colour map
    colormap(ax, maps{k});

    % Add the colour bar
    cb = colorbar(ax);
    cb.FontName = 'Times New Roman';
    cb.FontSize = 12;
    cb.Label.String = units{k};
    cb.Label.FontName = 'Times New Roman';
    cb.Label.FontSize = 13;

    if k == 1
        cb.Ticks = [900 1200 1500 1800 2100];
    else
        cb.Ticks = [0 25 50 75 100];
        cb.TickLabels = {'0%', '25%', '50%', '75%', '100%'};
    end

    % Display the result inside every zone
    for r = 0:7
        for c = 0:7
            text(ax, c, r, ...
                sprintf(formats{k}, data{k}(r + 1, c + 1)), ...
                'HorizontalAlignment', 'center', ...
                'VerticalAlignment', 'middle', ...
                'Color', 'black', ...
                'FontName', 'Times New Roman', ...
                'FontSize', 9);
        end
    end
end

drawnow;

%% 8. Export high-quality PNG and vector PDF

[~, baseName, ~] = fileparts(file);

outputName = [baseName '_' positionKey '_heatmaps'];

pngPath = fullfile(folder, [outputName '.png']);
pdfPath = fullfile(folder, [outputName '.pdf']);

% 600 DPI PNG for insertion into Word
exportgraphics(fig, pngPath, ...
    'Resolution', 600, ...
    'BackgroundColor', 'white');

% Vector PDF for sharp text and borders when enlarged
exportgraphics(fig, pdfPath, ...
    'ContentType', 'vector', ...
    'BackgroundColor', 'white');

%% 9. Display the numerical summary

nearZonesPerFrame = sum(nearReadings, 2);

fprintf('\nPosition: %s\n', positionName);
fprintf('Frames analysed: %d\n', nFrames);

fprintf('Zones with median below %d mm: %d\n', ...
    foregroundThreshold, ...
    sum(zoneMedians < foregroundThreshold));

fprintf('Mean near zones per frame: %.2f\n', ...
    mean(nearZonesPerFrame));

fprintf('Range of near-zone count: %d to %d\n', ...
    min(nearZonesPerFrame), ...
    max(nearZonesPerFrame));

fprintf('Persistent zones (at least 90%% near response): %d\n', ...
    sum(zoneNearPercentages >= 90));

fprintf('\nPNG saved: %s\n', pngPath);
fprintf('PDF saved: %s\n\n', pdfPath);