function setupFeedDrivePath()
%SETUPFEEDDRIVEPATH Add project source files to the MATLAB path.

repoRoot = fileparts(mfilename('fullpath'));
addpath(fullfile(repoRoot, 'src'));

end
