% Export the three saved formal runs. This script never starts a simulation.
videoFolder = fileparts(mfilename('fullpath'));
addpath(videoFolder);
trajectoryVideoFiles = export_comparison_videos();
disp(trajectoryVideoFiles);
