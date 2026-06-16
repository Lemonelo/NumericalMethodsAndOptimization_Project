function [best_params, best_cost, closed_loop_sys] = run_ga(plant, num_vars, lb, ub)
    disp('--- Running Genetic Algorithm (GA) ---');
    
    % Configuration of options
    options = optimoptions('ga', ...
        'PopulationSize', 50, ...
        'MaxGenerations', 40, ...
        'PlotFcn', {@gaplotbestf, @gaplotdistance}, ...
        'Display', 'iter');
        
    % Anonymous function
    objective_function = @(K) AssesmentCriteriaFun(K, plant);
    
    % Running the algorithm
    [best_params, best_cost] = ga(objective_function, num_vars, ...
        [], [], [], [], lb, ub, [], options);
        
    % Building a closed-loop system with optimal settings
    controller = pid(best_params(1), best_params(2), best_params(3));
    closed_loop_sys = feedback(controller * plant, 1);
    
    % Printing results in the console
    fprintf('GA Results: Kp = %.4f | Ki = %.4f | Kd = %.4f | Cost = %.4f\n\n', ...
        best_params(1), best_params(2), best_params(3), best_cost);
end