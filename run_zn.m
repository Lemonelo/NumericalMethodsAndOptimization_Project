function [best_params, best_cost, closed_loop_sys] = run_zn(plant)
    disp('--- Running Ziegler-Nichols Method ---');
    
    % The margin function returns gain margin (Gm) and frequency (Wcg)
    % Gm is our Ku (critical gain), and Wcg allows us to calculate Tu
    [Ku, ~, Wu, ~] = margin(plant);
    
    % Protection against systems that cannot oscillate
    if isinf(Ku)
        error('The plant cannot enter into oscillations! Add delay to the plant.');
    end
    
    % Calculating Ziegler-Nichols 

    Tu = 2 * pi / Wu; 
    
    Kp = 0.6 * Ku;
    Ti = 0.5 * Tu;
    Td = 0.125 * Tu;
   
    Ki = Kp / Ti;
    Kd = Kp * Td;
    
    best_params = [Kp, Ki, Kd];
    
    % Closed-loop system with Z-N
    controller = pid(Kp, Ki, Kd);
    closed_loop_sys = feedback(controller * plant, 1);
    
    % Calculating the cost
    sim_time = 0:0.1:20;
    [y, t] = step(closed_loop_sys, sim_time);
    e = 1 - y;
    best_cost = trapz(t, t .* abs(e)); 
    
    % Results
    fprintf('Z-N Results: Kp = %.4f | Ki = %.4f | Kd = %.4f | Cost = %.4f\n\n', ...
        Kp, Ki, Kd, best_cost);
end