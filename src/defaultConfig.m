function config = defaultConfig()
%DEFAULTCONFIG Return the default deterministic simulation configuration.

config.controller = "ASMCU";
config.trajectory = "sharp";
config.noise = true;
config.modelCase = "nominal";
config.friction = "stribeck";
config.disturbance = true;
config.saturation = true;
config.saveFigures = false;
config.outputDir = fullfile(pwd, "outputs");
config.randomSeed = 0;

end
