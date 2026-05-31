function figHandles = plotSimulationResults(results)
%PLOTSIMULATIONRESULTS Plot trajectories, tracking errors, and inputs.

controllerNames = fieldnames(results.position.x);
t = results.time;
figHandles = gobjects(1,3);

figHandles(1) = figure('Name', 'xy_tracking');
plot(results.reference.x * 1000, results.reference.y * 1000, 'k--', ...
    'DisplayName', 'Reference');
hold on;
for iController = 1:numel(controllerNames)
    controllerName = controllerNames{iController};
    plot(results.position.x.(controllerName) * 1000, ...
        results.position.y.(controllerName) * 1000, ...
        'DisplayName', controllerName);
end
xlabel('X position (mm)');
ylabel('Y position (mm)');
axis equal;
legend('show', 'Location', 'northoutside', 'Orientation', 'horizontal');

figHandles(2) = figure('Name', 'tracking_error');
subplot(2,1,1);
hold on;
for iController = 1:numel(controllerNames)
    controllerName = controllerNames{iController};
    plot(t, results.error.x.(controllerName) * 1000, 'DisplayName', controllerName);
end
ylabel('X error (mm)');
legend('show', 'Location', 'northoutside', 'Orientation', 'horizontal');

subplot(2,1,2);
hold on;
for iController = 1:numel(controllerNames)
    controllerName = controllerNames{iController};
    plot(t, results.error.y.(controllerName) * 1000, 'DisplayName', controllerName);
end
xlabel('Time (s)');
ylabel('Y error (mm)');
legend('show', 'Location', 'northoutside', 'Orientation', 'horizontal');

figHandles(3) = figure('Name', 'control_input');
subplot(2,1,1);
hold on;
for iController = 1:numel(controllerNames)
    controllerName = controllerNames{iController};
    plot(t, results.input.x.(controllerName), 'DisplayName', controllerName);
end
ylabel('X input (A)');
legend('show', 'Location', 'northoutside', 'Orientation', 'horizontal');

subplot(2,1,2);
hold on;
for iController = 1:numel(controllerNames)
    controllerName = controllerNames{iController};
    plot(t, results.input.y.(controllerName), 'DisplayName', controllerName);
end
xlabel('Time (s)');
ylabel('Y input (A)');
legend('show', 'Location', 'northoutside', 'Orientation', 'horizontal');

if results.config.saveFigures
    if ~exist(results.config.outputDir, 'dir')
        mkdir(results.config.outputDir);
    end

    for iFig = 1:numel(figHandles)
        figName = get(figHandles(iFig), 'Name');
        exportgraphics(figHandles(iFig), ...
            fullfile(results.config.outputDir, [figName, '.pdf']), ...
            'ContentType', 'vector');
    end
end

end
