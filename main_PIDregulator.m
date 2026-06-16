clear all; close all; clc;

%% 1 Task parameters definition
% Heater model
plant = tf(1, [1 2 1], 'InputDelay', 0.5);

% boundaries for GA and PSO
num_vars = 3; 
lb = [0, 0, 0];       
ub = [10, 10, 10];    

%% 2 Running algorithms
[params_zn, cost_zn, sys_zn] = run_zn(plant);
[params_ga, cost_ga, sys_ga] = run_ga(plant, num_vars, lb, ub);
[params_pso, cost_pso, sys_pso] = run_pso(plant, num_vars, lb, ub);
[params_custom_ga, cost_custom_ga, sys_custom_ga] = run_custom_ga(plant, num_vars, lb, ub);
[params_custom_pso, cost_custom_pso, sys_custom_pso] = run_custom_pso(plant, num_vars, lb, ub);

%% 3 Tests and simulations 
% Extraction of pid parameters for all controllers
C_zn         = pid(params_zn(1), params_zn(2), params_zn(3));
C_ga         = pid(params_ga(1), params_ga(2), params_ga(3));
C_pso        = pid(params_pso(1), params_pso(2), params_pso(3));
C_custom_ga  = pid(params_custom_ga(1), params_custom_ga(2), params_custom_ga(3));
C_custom_pso = pid(params_custom_pso(1), params_custom_pso(2), params_custom_pso(3));

controllers = {C_zn, C_ga, C_pso, C_custom_ga, C_custom_pso};
method_names = {'Ziegler-Nichols', 'Built-in GA', 'Built-in PSO', 'Custom GA', 'Custom PSO'};
signal_names = {'Step Response', 'Staircase Trajectory', 'Sinusoidal Trajectory'};
colors = {'k', 'b', 'm', 'g', 'r'};

% Loop for 3 signal tests
for s = 1:3
    
    if s == 1
        % Settings for step
        t_max = 10;
        t_dist = 6;
    else
        % Settings for staircase and sin
        t_max = 40;
        t_dist = 20;
    end
    
    t = 0:0.05:t_max;
    
    % Signal generation
    if s == 1
        r_current = ones(size(t));
    elseif s == 2
        r_current = zeros(size(t));
        r_current(t >= 0  & t < 15) = 1;   
        r_current(t >= 15 & t < 25) = 0.5; 
        r_current(t >= 25) = 1.5;          
    elseif s == 3
        r_current = sin(0.60 * t); 
    end
    
    % Disturbance generation
    d_disturbance = zeros(size(t));
    d_disturbance(t >= t_dist) = -0.5; 
    
    % Plotting
    figure('Name', ['Comparison: ', signal_names{s}], 'Position', [100, 100, 900, 700]);
    
    % Normal plot
    subplot(2, 1, 1);
    plot(t, r_current, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 2); hold on;
    
    for i = 1:5
        sys = feedback(controllers{i} * plant, 1);
        y = lsim(sys, r_current, t);
        plot(t, y,'Color', colors{i},'LineWidth', 1.5);
    end
    
    title(['Signal: ', signal_names{s}, ' (No Disturbances)']);
    ylabel('System Output');
    grid on;
    xlim([0, t_max]);
    legend(['Reference Signal', method_names], 'Location', 'best'); 
    
    % Plot with disturbance
    subplot(2, 1, 2);
    plot(t, r_current, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 2); hold on;
    
    for i = 1:5
        sys_ry = feedback(controllers{i} * plant, 1); 
        sys_dy = feedback(plant, controllers{i});     
        
        y_r = lsim(sys_ry, r_current, t);
        y_d = lsim(sys_dy, d_disturbance, t);
        y_total = y_r + y_d;
        
        plot(t, y_total,'Color', colors{i},'LineWidth', 1.5);
    end
    
    % Highlighting the disturbance
    xline(t_dist, '--r', 'Disturbance', 'LineWidth', 1.5, 'LabelOrientation', 'horizontal', 'LabelHorizontalAlignment', 'left');
    
    title(sprintf('Signal: %s (Disturbance occurs at %ds)', signal_names{s}, t_dist));
    xlabel('Time [s]');
    ylabel('System Output');
    grid on;
    xlim([0, t_max]);
end

%% 4 Zoomed Step Response Plot to compare assesment criteria
figure('Name', 'Zoomed Step Response');

t = 0:0.05:10; 
r = ones(size(t));

plot(t, r, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 2); hold on;

for i = 1:5
    sys = feedback(controllers{i} * plant, 1);
    y = lsim(sys, r, t);
    plot(t, y, 'Color', colors{i}, 'LineWidth', 1.5);
end

title('Zoomed Step Response Comparison');
xlabel('Time [s]');
ylabel('System Output');
grid on;
xlim([0.5, 6]);        
ylim([0, 1.5]);    

legend(['Reference Signal', method_names], 'Location', 'best');

%% 5 Print PID Parameters
disp(' ');
disp('========================================================');
disp('   FINAL PID CONTROLLER PARAMETERS & ITAE COST');
disp('========================================================');
disp('Format: [Kp, Ki, Kd] | ITAE Cost');
fprintf('%-20s : [%.4f, %.4f, %.4f] | ITAE: %.4f\n', method_names{1}, params_zn(1), params_zn(2), params_zn(3), cost_zn);
fprintf('%-20s : [%.4f, %.4f, %.4f] | ITAE: %.4f\n', method_names{2}, params_ga(1), params_ga(2), params_ga(3), cost_ga);
fprintf('%-20s : [%.4f, %.4f, %.4f] | ITAE: %.4f\n', method_names{3}, params_pso(1), params_pso(2), params_pso(3), cost_pso);
fprintf('%-20s : [%.4f, %.4f, %.4f] | ITAE: %.4f\n', method_names{4}, params_custom_ga(1), params_custom_ga(2), params_custom_ga(3), cost_custom_ga);
fprintf('%-20s : [%.4f, %.4f, %.4f] | ITAE: %.4f\n', method_names{5}, params_custom_pso(1), params_custom_pso(2), params_custom_pso(3), cost_custom_pso);
disp('========================================================');