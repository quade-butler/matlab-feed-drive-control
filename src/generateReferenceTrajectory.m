function reference = generateReferenceTrajectory(trajectory, T, feed)
%GENERATEREFERENCETRAJECTORY Build x/y feed-drive reference trajectories.

feedrate = feed / (1000 * 60);  % convert mm/min to m/s
trajectory = upper(string(trajectory));

switch trajectory
    case "CIRCLE"
        radius = 0.05;
        [reference.x, reference.xDot, reference.xDDot] = circleRef(radius, feedrate, T, 0);
        [reference.y, reference.yDot, reference.yDDot] = circleRef(radius, feedrate, T, 1);
    case "SHARP"
        startPosition = 0.025;
        travelLength = 0.05;
        [reference.x, reference.xDot, reference.xDDot, ...
            reference.y, reference.yDot, reference.yDDot] = ...
            sharpRef(startPosition, travelLength, feedrate, T);
    otherwise
        error('generateReferenceTrajectory:InvalidTrajectory', ...
            'Unsupported trajectory "%s".', char(trajectory));
end

end
