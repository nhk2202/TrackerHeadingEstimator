data = readtable('data.csv');

KF = YawEst;

figName1 = 'Yaw Estimation';
fig1 = findobj(0, 'Type', 'figure', 'Name', figName1);
if isempty(fig1)
    fig1 = figure('Name', figName1);
else
    clf(fig1)
    figure(fig1)
end
hPlotMagMeas = plot(NaN, NaN, 'g.', 'MarkerSize', 12);
hold on
hPlotGnssMeas = plot(NaN, NaN, 'm.', 'MarkerSize', 12);
hPlotYaw = plot(NaN, NaN, 'b-', 'LineWidth', 1.5);
grid on
title('Yaw Estimation vs Measurements')
xlabel('Time (s)')
ylabel('Yaw (deg)')
xlim([0, 600])
ylim([0, 360])
legend([hPlotYaw, hPlotMagMeas, hPlotGnssMeas], 'Estimated Yaw', 'Mag Heading', 'GNSS Heading')

figName2 = 'Gyro Z Bias';
fig2 = findobj(0, 'Type', 'figure', 'Name', figName2);
if isempty(fig2)
    fig2 = figure('Name', figName2, 'Position', [720, 500, 600, 400]);
else
    clf(fig2)
    figure(fig2)
end
hPlotBias = plot(NaN, NaN, 'r-', 'LineWidth', 1.5);
grid on
title('Gyro Z Bias')
xlabel('Time (s)')
ylabel('Bias (deg/s)')
xlim([0, 600])

figName3 = 'Sensor Update Flags';
fig3 = findobj(0, 'Type', 'figure', 'Name', figName3);
if isempty(fig3)
    fig3 = figure('Name', figName3, 'Position', [410, 50, 600, 600]);
else
    clf(fig3)
    figure(fig3)
end

subplot(3, 1, 1)
hPlotGyro = plot(NaN, NaN, 'b.', 'MarkerSize', 8);
grid on
title('Gyro usage')
ylabel('isUsingGyro')
xlim([0, 600])
ylim([-0.2, 1.2])

subplot(3, 1, 2)
hPlotMag = plot(NaN, NaN, 'go', 'MarkerSize', 6);
grid on
title('Mag usage')
ylabel('isUsingMag')
xlim([0, 600])
ylim([-0.2, 1.2])

subplot(3, 1, 3)
hPlotGnss = plot(NaN, NaN, 'ms', 'MarkerSize', 6);
grid on
title('GNSS usage')
ylabel('isUsingGNSS')
xlabel('Time (s)')
xlim([0, 600])
ylim([-0.2, 1.2])

num_samples = length(data.time);

yaws = zeros(num_samples, 1);
biases = zeros(num_samples, 1);
usingGyros = zeros(num_samples, 1);
usingMags = zeros(num_samples, 1);
usingGnsses = zeros(num_samples, 1);

for ii = 1:num_samples
    KF = KF.pushData(data.time(ii), data.gyroZ(ii), data.magX(ii),...
        data.magY(ii), data.gnssHead(ii), data.isNewGnss(ii),...
        data.isGoodGnss(ii));
    [yaw, gyroZBias, isUsingGyro, isUsingMag, isUsingGNSS] = KF.getEst;

    yaws(ii) = yaw;
    biases(ii) = gyroZBias;
    usingGyros(ii) = isUsingGyro;
    usingMags(ii) = isUsingMag;
    usingGnsses(ii) = isUsingGNSS;

    if mod(ii, 100) == 0 || ii == num_samples
        time_history = data.time(1:ii);
        mag_headings = mod(-atan2(data.magY(1:ii), data.magX(1:ii)), 2*pi);

        mag_times = time_history(1:5:end);
        mag_vals = mag_headings(1:5:end);

        gnss_idx = (data.isGoodGnss(1:ii) == 1);
        gnss_times = time_history(gnss_idx);
        gnss_vals = data.gnssHead(1:ii);
        gnss_vals = gnss_vals(gnss_idx);

        gnss_update_vals = usingGnsses(1:ii);
        gnss_update_vals = gnss_update_vals(gnss_idx);

        set(hPlotYaw, 'XData', time_history, 'YData', rad2deg(yaws(1:ii)))
        set(hPlotMagMeas, 'XData', mag_times, 'YData', rad2deg(mag_vals))
        set(hPlotGnssMeas, 'XData', gnss_times, 'YData', rad2deg(gnss_vals))

        set(hPlotBias, 'XData', time_history, 'YData', rad2deg(biases(1:ii)))

        set(hPlotGyro, 'XData', time_history, 'YData', usingGyros(1:ii))
        set(hPlotMag, 'XData', time_history, 'YData', usingMags(1:ii))
        set(hPlotGnss, 'XData', gnss_times, 'YData', gnss_update_vals)
        drawnow
    end
end
