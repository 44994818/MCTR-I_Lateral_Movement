clear; clc; close all;

%% Motor and drivetrain inputs
n0 = 350;                      % Geared motor no-load output speed [rpm]
Tstall = 5.2 * 0.0980665;      % Stall torque per motor [N*m]
D = 0.070;                     % Effective wheel rolling diameter [m]
r = D / 2;
k = 30 / 24;                   % Wheel speed / geared motor output speed
eta = 0.90;                    % Assumed bevel-gear efficiency
Nmotors = 4;

Crr = 0.0327;                  % Assumed rolling-resistance coefficient
g = 9.81;                      % Gravitational acceleration [m/s^2]
trolleyMass = 5.9;             % Unloaded moving mass during testing [kg]
designPayload = 20;            % Additional design payload [kg]
unloadedTarget = 1.0;          % Unloaded speed threshold [m/s]

%% Measured results
% Columns: added payload [kg], runs, mean speed over 1 m [m/s]
testData = [
     0, 3, 1.332
     5, 3, 1.197
    10, 3, 1.078
    15, 3, 1.010
    20, 3, 0.934
    25, 3, 0.779
    30, 3, 0.695
];

addedLoad = testData(:, 1);
completedRuns = testData(:, 2);
measuredSpeed = testData(:, 3);

%% Theoretical torque, force and steady speed
n = linspace(0, n0, 300);
T = Tstall .* (1 - n / n0);
v = (2 * pi * r / 60) .* k .* n;
Fdrive = Nmotors .* eta .* T ./ (k * r);

totalMass = trolleyMass + addedLoad;
Frr = Crr .* totalMass .* g;

% Steady speed occurs where available drive force equals rolling resistance.
predictedSpeed = interp1(flip(Fdrive), flip(v), Frr, 'linear', NaN);
forceAtTarget = interp1(v, Fdrive, unloadedTarget, 'linear', NaN);

i0 = find(addedLoad == 0, 1);
i20 = find(addedLoad == designPayload, 1);

%% Figure 1 - Motor torque versus speed
figTorque = figure('Color', 'w', 'Name', 'Motor torque-speed model');
plot(n, T, 'b-', 'LineWidth', 2, ...
    'DisplayName', 'Linear motor model');
hold on;
scatter(245, 1.4 * 0.0980665, 50, 'filled', ...
    'DisplayName', 'Listed maximum-efficiency point');

grid on;
xlabel('Geared motor output speed [rpm]');
ylabel('Torque per motor [N.m]');
title('Estimated motor torque-speed curve');
legend('Location', 'northeast');

exportgraphics(figTorque, 'Motor_Torque_Speed_Curve.png', ...
    'Resolution', 300);

%% Figure 2 - Drive force with predicted and measured speeds
figForce = figure('Color', 'w', 'Name', 'Drive force and trolley speeds');
plot(v, Fdrive, 'k-', 'LineWidth', 2, ...
    'DisplayName', 'Available drive force');
hold on;

cases = [i0, i20];
caseColors = {'b', 'r'};

for j = 1:numel(cases)
    idx = cases(j);
    caseColor = caseColors{j};
    loadLabel = sprintf('%g kg added', addedLoad(idx));

    % Horizontal dashed line: estimated rolling resistance.
    yline(Frr(idx), [caseColor '--'], ...
        sprintf('%.1f kg total', totalMass(idx)), ...
        'LabelHorizontalAlignment', 'left', ...
        'HandleVisibility', 'off');

    % Dot: predicted steady speed at the force-balance intersection.
    scatter(predictedSpeed(idx), Frr(idx), 65, caseColor, 'filled', ...
        'DisplayName', sprintf('%s: predicted %.3f m/s', ...
        loadLabel, predictedSpeed(idx)));

    % Vertical solid line: measured mean speed over 1 m.
    xline(measuredSpeed(idx), [caseColor '-'], 'LineWidth', 1.5, ...
        'DisplayName', sprintf('%s: measured %.3f m/s', ...
        loadLabel, measuredSpeed(idx)));
end

grid on;
xlim([0, 1.05 * max(v)]);
xlabel('Trolley speed [m/s]');
ylabel('Force [N]');
title('Drive force, rolling resistance and measured speeds');
legend('Location', 'northeast');

exportgraphics(figForce, 'Drive_Force_With_Measured_Speeds.png', ...
    'Resolution', 300);

%% Figure 3 - Predicted and measured speed versus added payload
figComparison = figure('Color', 'w', 'Name', 'Speed versus payload');
plot(addedLoad, predictedSpeed, 'b-o', 'LineWidth', 2, ...
    'DisplayName', 'Predicted steady speed');
hold on;
plot(addedLoad, measuredSpeed, 'k-s', 'LineWidth', 2, ...
    'MarkerFaceColor', 'k', ...
    'DisplayName', 'Measured mean over 1 m (3 runs)');

grid on;
xticks(addedLoad);
xlabel('Added payload [kg]');
ylabel('Trolley speed [m/s]');
title('Predicted and measured speed versus added payload');
legend('Location', 'southwest');

exportgraphics(figComparison, 'Trolley_Speed_Theory_vs_Test.png', ...
    'Resolution', 300);

%% Results table
speedDifference = predictedSpeed - measuredSpeed;

results = table(addedLoad, totalMass, completedRuns, predictedSpeed, ...
    measuredSpeed, speedDifference, 'VariableNames', ...
    {'AddedPayload_kg', 'TotalMovingMass_kg', 'CompletedRuns', ...
     'PredictedSteadySpeed_ms', 'MeasuredAverageSpeed_ms', ...
     'PredictionMinusMeasured_ms'});

fprintf('Predicted drive force at %.2f m/s: %.2f N\n', ...
    unloadedTarget, forceAtTarget);
disp(results);