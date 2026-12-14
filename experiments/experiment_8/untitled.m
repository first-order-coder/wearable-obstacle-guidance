%% Experiment 8: Sensor update-rate figures
% Creates Figures 17, 18 and 19 from the original measurement logs.
% Requires MATLAB R2020b or later.
%
% All recorded intervals are retained, including the short initial
% VL53L5CX intervals in Combined Run 1.

clc;

%% 1. Select the five measurement files

prompts = {
    'Select STANDALONE VL53L1X file: alone_vl53l1x.txt'
    'Select STANDALONE VL53L5CX file: alone_vl53l5cx.txt'
    'Select COMBINED RUN 1: use the CORRECTED Run 1 file'
    'Select COMBINED RUN 2: run2.txt'
    'Select COMBINED RUN 3: run3.txt'
};

filePaths = cell(5, 1);
startFolder = pwd;

for k = 1:5

    fprintf('\n%s\n', prompts{k});

    [fileName, folderName] = uigetfile( ...
        {'*.txt;*.csv;*.log', 'Measurement logs (*.txt, *.csv, *.log)'; ...
         '*.*', 'All files'}, ...
        prompts{k}, startFolder);

    if isequal(fileName, 0)
        fprintf('File selection cancelled.\n');
        return
    end

    filePaths{k} = fullfile(folderName, fileName);
    startFolder = folderName;

end

%% 2. Select the output folder

outputFolder = uigetdir(startFolder, ...
    'Select a folder for the generated figures');

if isequal(outputFolder, 0)
    fprintf('Output folder selection cancelled.\n');
    return
end

%% 3. Read the timestamps

sensorNames = ["VL53L1X", "VL53L5CX"];

conditionNames = [
    "Standalone"
    "Combined Run 1"
    "Combined Run 2"
    "Combined Run 3"
];

% Rows represent operating conditions.
% Column 1 = VL53L1X.
% Column 2 = VL53L5CX.

logs = cell(4, 2);

% Standalone files
logs{1, 1} = readTimingLog( ...
    filePaths{1}, sensorNames(1), false);

logs{1, 2} = readTimingLog( ...
    filePaths{2}, sensorNames(2), false);

% Combined files
for condition = 2:4

    combinedFile = filePaths{condition + 1};

    for sensor = 1:2

        logs{condition, sensor} = readTimingLog( ...
            combinedFile, sensorNames(sensor), true);

    end

end

%% 4. Check that the combined recordings are distinct

for a = 2:3

    for b = a+1:4

        sameL1 = isequal( ...
            logs{a, 1}.timestamp_us, ...
            logs{b, 1}.timestamp_us);

        sameL5 = isequal( ...
            logs{a, 2}.timestamp_us, ...
            logs{b, 2}.timestamp_us);

        if sameL1 && sameL5

            error(['%s and %s contain identical timestamp series. ' ...
                   'Check that you selected the correct separate files.'], ...
                   char(conditionNames(a)), ...
                   char(conditionNames(b)));

        end

    end

end

%% 5. Calculate timing statistics

numberReadings = zeros(4, 2);
numberIntervals = zeros(4, 2);

meanInterval_ms = zeros(4, 2);
sdInterval_ms = zeros(4, 2);

minimumInterval_ms = zeros(4, 2);
maximumInterval_ms = zeros(4, 2);

for condition = 1:4

    for sensor = 1:2

        intervals = logs{condition, sensor}.interval_ms;

        numberReadings(condition, sensor) = ...
            numel(logs{condition, sensor}.timestamp_us);

        numberIntervals(condition, sensor) = numel(intervals);

        meanInterval_ms(condition, sensor) = mean(intervals);

        % Sample standard deviation: denominator N - 1
        sdInterval_ms(condition, sensor) = std(intervals, 0);

        minimumInterval_ms(condition, sensor) = min(intervals);

        maximumInterval_ms(condition, sensor) = max(intervals);

    end

end

% Observed frequency is the reciprocal of the mean interval.
% Intervals are in milliseconds, so use 1000 / mean interval.
observedFrequency_Hz = 1000 ./ meanInterval_ms;

%% 6. Display the calculated results

resultsTable = table( ...
    repelem(conditionNames, 2), ...
    repmat(sensorNames(:), 4, 1), ...
    reshape(numberReadings.', [], 1), ...
    reshape(numberIntervals.', [], 1), ...
    reshape(meanInterval_ms.', [], 1), ...
    reshape(sdInterval_ms.', [], 1), ...
    reshape(minimumInterval_ms.', [], 1), ...
    reshape(maximumInterval_ms.', [], 1), ...
    reshape(observedFrequency_Hz.', [], 1), ...
    'VariableNames', { ...
        'Condition', ...
        'Sensor', ...
        'Readings', ...
        'Intervals', ...
        'MeanInterval_ms', ...
        'SampleSD_ms', ...
        'MinimumInterval_ms', ...
        'MaximumInterval_ms', ...
        'ObservedFrequency_Hz'});

disp(resultsTable);

%% 7. Figure appearance

% Blue = VL53L1X
% Orange = VL53L5CX

sensorColours = [
    0.00 0.45 0.74
    0.85 0.33 0.10
];

%% 8. Figure 17: Observed update frequency

fig17 = makeGroupedBarFigure( ...
    observedFrequency_Hz, ...
    conditionNames, ...
    sensorNames, ...
    sensorColours, ...
    'Observed sensor update frequency', ...
    'Observed update frequency (Hz)');

set(fig17, ...
    'Name', 'Figure 17 - Observed update frequency', ...
    'NumberTitle', 'off');

saveReportFigure(fig17, outputFolder, ...
    'Figure_17_Update_Frequency');

%% 9. Figure 18: Standard deviation of acquisition intervals

fig18 = makeGroupedBarFigure( ...
    sdInterval_ms, ...
    conditionNames, ...
    sensorNames, ...
    sensorColours, ...
    'Variation in intervals between logged readings', ...
    'Sample standard deviation of interval (ms)');

set(fig18, ...
    'Name', 'Figure 18 - Interval standard deviation', ...
    'NumberTitle', 'off');

saveReportFigure(fig18, outputFolder, ...
    'Figure_18_Interval_Standard_Deviation');

%% 10. Figure 19: Consecutive intervals during Combined Run 1

fig19 = figure( ...
    'Color', 'white', ...
    'Units', 'centimeters', ...
    'Position', [2 2 24 19], ...
    'Name', 'Figure 19 - Combined Run 1 intervals', ...
    'NumberTitle', 'off');

layout = tiledlayout(2, 1, ...
    'TileSpacing', 'compact', ...
    'Padding', 'compact');

% Nominal intervals corresponding to requested sensor rates.
nominalInterval_ms = [50, 1000/15];

for sensor = 1:2

    ax = nexttile(layout);

    % Row 2 corresponds to Combined Run 1.
    intervals = logs{2, sensor}.interval_ms;

    intervalNumber = (1:numel(intervals)).';

    recordedLine = plot(ax, ...
        intervalNumber, intervals, ...
        '-', ...
        'Color', sensorColours(sensor, :), ...
        'LineWidth', 1.0);

    hold(ax, 'on');

    nominalLine = yline(ax, ...
        nominalInterval_ms(sensor), ...
        '--', ...
        'Color', [0.35 0.35 0.35], ...
        'LineWidth', 1.1);

    set(ax, ...
        'FontName', 'Times New Roman', ...
        'FontSize', 11, ...
        'LineWidth', 0.8, ...
        'TickDir', 'out', ...
        'Box', 'on');

    grid(ax, 'on');

    ax.GridAlpha = 0.15;

    xlabel(ax, 'Interval number', ...
        'FontName', 'Times New Roman', ...
        'FontSize', 12);

    ylabel(ax, 'Interval (ms)', ...
        'FontName', 'Times New Roman', ...
        'FontSize', 12);

    title(ax, sprintf('%s - Combined Run 1', ...
        char(sensorNames(sensor))), ...
        'FontName', 'Times New Roman', ...
        'FontSize', 13, ...
        'FontWeight', 'bold');

    xlim(ax, [1 numel(intervals)]);

    % Set the vertical scale to include every recorded interval
    % and the nominal reference interval.
    valuesForLimits = [
        intervals
        nominalInterval_ms(sensor)
    ];

    lowerValue = min(valuesForLimits);
    upperValue = max(valuesForLimits);

    padding = max(2, 0.12 * (upperValue - lowerValue));

    ylim(ax, [
        max(0, lowerValue - padding)
        upperValue + padding
    ]);

    nominalLabel = sprintf('Nominal interval: %.2f ms', ...
        nominalInterval_ms(sensor));

    legend(ax, ...
        [recordedLine, nominalLine], ...
        {'Logged interval', nominalLabel}, ...
        'Location', 'northoutside', ...
        'Orientation', 'horizontal', ...
        'FontName', 'Times New Roman', ...
        'FontSize', 10, ...
        'Box', 'off');

    % Highlight the first two VL53L5CX intervals.
    % They remain included in all calculations.
    if sensor == 2 && numel(intervals) >= 2

        scatter(ax, ...
            [1 2], intervals(1:2), ...
            30, sensorColours(sensor, :), ...
            'filled', ...
            'HandleVisibility', 'off');

        text(ax, 8, intervals(1), ...
            sprintf('First interval: %.3f ms', intervals(1)), ...
            'FontName', 'Times New Roman', ...
            'FontSize', 10, ...
            'VerticalAlignment', 'bottom', ...
            'Color', [0.15 0.15 0.15]);

        text(ax, 8, intervals(2), ...
            sprintf('Second interval: %.3f ms', intervals(2)), ...
            'FontName', 'Times New Roman', ...
            'FontSize', 10, ...
            'VerticalAlignment', 'bottom', ...
            'Color', [0.15 0.15 0.15]);

    end

end

saveReportFigure(fig19, outputFolder, ...
    'Figure_19_Combined_Run_1_Intervals');

fprintf('\nFigures 17, 18 and 19 have been generated.\n');
fprintf('PNG and PDF files were saved in:\n%s\n', outputFolder);

%% Local function: Read timestamps from a measurement log

function data = readTimingLog(filePath, sensorName, combinedExpected)

    lines = readlines(filePath);

    % Remove an Arduino Serial Monitor time prefix if present.
    % Example: 12:34:56.789 -> VL53L1X,1,...
    lines = regexprep(lines, ...
        '^\s*\d{1,2}:\d{2}:\d{2}\.\d+\s*->\s*', '');

    lines = strip(lines);

    % Find the CSV header while ignoring boot messages and summaries.
    headerMask = ...
        startsWith(lines, "Sample,Timestamp_us,") | ...
        startsWith(lines, "Sensor,Sample,Timestamp_us,");

    headerRows = find(headerMask);

    if numel(headerRows) ~= 1

        error(['Expected one measurement header in:\n%s\n' ...
               'Check that this file contains one recording.'], ...
               filePath);

    end

    headerRow = headerRows(1);
    headers = strip(split(lines(headerRow), ','));

    sampleColumn = find(headers == "Sample", 1);
    timeColumn = find(headers == "Timestamp_us", 1);
    sensorColumn = find(headers == "Sensor", 1);

    if isempty(sampleColumn) || isempty(timeColumn)

        error('Sample or Timestamp_us column missing in:\n%s', ...
            filePath);

    end

    combinedDetected = ~isempty(sensorColumn);

    if combinedDetected ~= combinedExpected

        error(['The selected file has the wrong format for this step:\n%s\n' ...
               'Check the standalone and combined file selections.'], ...
               filePath);

    end

    requiredColumns = max([sampleColumn, timeColumn, sensorColumn]);

    sampleNumbers = zeros(numel(lines), 1);
    timestamps = zeros(numel(lines), 1);

    count = 0;

    for row = headerRow+1:numel(lines)

        parts = strip(split(lines(row), ','));

        if numel(parts) < requiredColumns
            continue
        end

        if combinedDetected

            if parts(sensorColumn) ~= sensorName
                continue
            end

        end

        sampleValue = str2double(parts(sampleColumn));

        % Ignore text, blank lines and summary messages.
        if ~isfinite(sampleValue) || ...
                sampleValue < 1 || sampleValue ~= fix(sampleValue)
            continue
        end

        timestampValue = str2double(parts(timeColumn));

        if ~isfinite(timestampValue)

            error('Invalid timestamp for %s, sample %d, in:\n%s', ...
                char(sensorName), sampleValue, filePath);

        end

        count = count + 1;

        sampleNumbers(count) = sampleValue;
        timestamps(count) = timestampValue;

    end

    sampleNumbers = sampleNumbers(1:count);
    timestamps = timestamps(1:count);

    if count < 2

        error('Not enough readings found for %s in:\n%s', ...
            char(sensorName), filePath);

    end

    if any(diff(sampleNumbers) ~= 1)

        error(['Sample numbers are not consecutive for %s in:\n%s\n' ...
               'Check for missing rows or multiple recordings.'], ...
               char(sensorName), filePath);

    end

    if any(diff(timestamps) <= 0)

        error('Timestamps are not strictly increasing for %s in:\n%s', ...
            char(sensorName), filePath);

    end

    if count ~= 300

        warning(['%s: found %d readings rather than the expected 300.\n' ...
                 'All available readings will be used.\nFile: %s'], ...
                 char(sensorName), count, filePath);

    end

    data.sample = sampleNumbers;
    data.timestamp_us = timestamps;

    % Calculate intervals independently for each sensor.
    data.interval_ms = diff(timestamps) / 1000;

end

%% Local function: Create a labelled grouped bar chart

function fig = makeGroupedBarFigure( ...
    values, conditions, sensors, colours, titleText, yLabelText)

    fig = figure( ...
        'Color', 'white', ...
        'Units', 'centimeters', ...
        'Position', [2 2 24 16]);

    ax = axes('Parent', fig);

    bars = bar(ax, values, 'grouped');

    hold(ax, 'on');

    for sensor = 1:numel(bars)

        bars(sensor).FaceColor = colours(sensor, :);
        bars(sensor).EdgeColor = 'none';

    end

    set(ax, ...
        'XTick', 1:numel(conditions), ...
        'XTickLabel', cellstr(conditions), ...
        'TickLabelInterpreter', 'none', ...
        'FontName', 'Times New Roman', ...
        'FontSize', 11, ...
        'LineWidth', 0.8, ...
        'TickDir', 'out', ...
        'Box', 'on');

    ax.YGrid = 'on';
    ax.XGrid = 'off';
    ax.GridAlpha = 0.15;

    xlabel(ax, 'Operating condition', ...
        'FontName', 'Times New Roman', ...
        'FontSize', 12);

    ylabel(ax, yLabelText, ...
        'FontName', 'Times New Roman', ...
        'FontSize', 12);

    title(ax, titleText, ...
        'FontName', 'Times New Roman', ...
        'FontSize', 14, ...
        'FontWeight', 'bold');

    legend(ax, bars, cellstr(sensors), ...
        'Location', 'northoutside', ...
        'Orientation', 'horizontal', ...
        'FontName', 'Times New Roman', ...
        'FontSize', 11, ...
        'Box', 'off');

    largestValue = max(values(:));

    ylim(ax, [0 largestValue * 1.18]);

    labelOffset = largestValue * 0.025;

    % Add the calculated value above every bar.
    for sensor = 1:numel(bars)

        xPositions = bars(sensor).XEndPoints;

        for condition = 1:size(values, 1)

            text(ax, ...
                xPositions(condition), ...
                values(condition, sensor) + labelOffset, ...
                sprintf('%.3f', values(condition, sensor)), ...
                'HorizontalAlignment', 'center', ...
                'VerticalAlignment', 'bottom', ...
                'FontName', 'Times New Roman', ...
                'FontSize', 10, ...
                'Color', 'black');

        end

    end

end

%% Local function: Export a high-quality PNG and vector PDF

function saveReportFigure(fig, outputFolder, fileStem)

    drawnow;

    exportgraphics(fig, ...
        fullfile(outputFolder, [fileStem '.png']), ...
        'Resolution', 600, ...
        'BackgroundColor', 'white');

    exportgraphics(fig, ...
        fullfile(outputFolder, [fileStem '.pdf']), ...
        'ContentType', 'vector', ...
        'BackgroundColor', 'white');

end