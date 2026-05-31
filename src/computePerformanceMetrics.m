function metrics = computePerformanceMetrics(contourError, inputX, inputY, Ke1, Ke2)
%COMPUTEPERFORMANCEMETRICS Calculate tracking and actuator-use metrics.

metrics.rmse = sqrt(mean(contourError.^2));
metrics.mae = mean(abs(contourError));
metrics.maxAbsError = max(abs(contourError));
metrics.meanAbsInputX = mean(abs(inputX / Ke1));
metrics.meanAbsInputY = mean(abs(inputY / Ke2));
metrics.maxAbsInputX = max(abs(inputX / Ke1));
metrics.maxAbsInputY = max(abs(inputY / Ke2));

end
