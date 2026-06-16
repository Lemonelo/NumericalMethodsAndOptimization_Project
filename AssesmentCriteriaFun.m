function cost = AssesmentCriteriaFun(K, plant)
    
    Kp = K(1); 
    Ki = K(2); 
    Kd = K(3);
   
    controller = pid(Kp, Ki, Kd);
    
    closed_loop_sys = feedback(controller * plant, 1);
    
    sim_time = 0:0.1:20;
    [y, t] = step(closed_loop_sys, sim_time);
    
    y_ref = 1; 
    e = y_ref - y;
    
    % Criterion selection 
    % cost = trapz(t, e.^2);          % ISE
    % cost = trapz(t, abs(e));        % IAE
      cost = trapz(t, t .* abs(e));     % ITAE
    
    % Protection against instability 
    % Aplling penalty if system overshoot or cost too high
    warning('off', 'all'); 
    info = stepinfo(closed_loop_sys);
    warning('on', 'all');

    if isnan(info.Overshoot) || info.Overshoot > 100 || cost > 1e4
        cost = 1e6; % Penalty value (penalty method)
    end  
end