function results = main()
%MAIN Run the default feed-drive controller simulation demo.

setupFeedDrivePath();

config = defaultConfig();
results = runFeedDriveSimulation(config);
plotSimulationResults(results);

end
