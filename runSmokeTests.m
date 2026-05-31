function runSmokeTests()
%RUNSMOKETESTS Exercise the public simulation API.

setupFeedDrivePath();

baseConfig = defaultConfig();

results = runFeedDriveSimulation(baseConfig);
assert(isfield(results, 'metrics'), 'Default run did not return metrics.');
assert(isfield(results.metrics, 'ASMCU'), 'Default run did not return ASMCU metrics.');

controllers = ["PID","PPI","ZPET","SMC","SMCU","ASMC","ASMCU"];
for iController = 1:numel(controllers)
    config = baseConfig;
    config.controller = controllers(iController);
    results = runFeedDriveSimulation(config);
    controllerName = char(controllers(iController));
    assert(isfield(results.metrics, controllerName), ...
        'Missing metrics for %s.', controllerName);
    assert(isfinite(results.metrics.(controllerName).rmse), ...
        'Non-finite RMSE for %s.', controllerName);
end

trajectories = ["sharp","circle"];
for iTrajectory = 1:numel(trajectories)
    config = baseConfig;
    config.controller = "all";
    config.trajectory = trajectories(iTrajectory);
    results = runFeedDriveSimulation(config);
    assert(numel(fieldnames(results.metrics)) == numel(controllers), ...
        'All-controller run did not return all controller metrics.');
end

try
    config = baseConfig;
    config.controller = "bad";
    runFeedDriveSimulation(config);
    error('runSmokeTests:ExpectedErrorMissing', ...
        'Invalid controller did not raise an error.');
catch err
    if ~strcmp(err.identifier, 'runFeedDriveSimulation:InvalidConfig')
        rethrow(err);
    end
end

fprintf('Smoke tests passed.\n');

end
