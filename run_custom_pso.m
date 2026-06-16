function [best_params, best_cost, closed_loop_sys] = run_custom_pso(plant, num_vars, lb, ub)
    disp('--- Running Custom Particle Swarm Optimization (PSO) ---');
    
    %% algorithm parameters
    swarm_size = 25;           
    num_iterations = 20;       
    
    w = 0.7;                   % inertia weight
    c1 = 1.5;                  % cognitive coefficient
    c2 = 1.5;                  % social coefficient
    
    %% 1. swarm initialization
    positions = zeros(swarm_size, num_vars);
    for j = 1:num_vars
        positions(:, j) = lb(j) + rand(swarm_size, 1) * (ub(j) - lb(j));
    end
    
    velocities = zeros(swarm_size, num_vars);
    
    % personal best (p_best) initialization
    P_best_positions = positions;
    P_best_costs = inf(swarm_size, 1);
    
    % global best (g_best) initialization
    G_best_position = zeros(1, num_vars);
    G_best_cost = inf;
    
    cost_history = zeros(num_iterations, 1);
    
    %% main optimization loop
    for iter = 1:num_iterations
        
        % 2. particle evaluation
        for i = 1:swarm_size
            current_cost = AssesmentCriteriaFun(positions(i, :), plant);
            
            % update personal best
            if current_cost < P_best_costs(i)
                P_best_costs(i) = current_cost;
                P_best_positions(i, :) = positions(i, :);
            end
            
            % update global best
            if current_cost < G_best_cost
                G_best_cost = current_cost;
                G_best_position = positions(i, :);
            end
        end
        
        cost_history(iter) = G_best_cost;
        fprintf('Iteration %d | Best global cost: %.4f\n', iter, G_best_cost);
        
        % 3. velocity and position updates
        for i = 1:swarm_size
            r1 = rand(1, num_vars); 
            r2 = rand(1, num_vars); 
            
            % velocity update
            velocities(i, :) = w * velocities(i, :) ...
                              + c1 * r1 .* (P_best_positions(i, :) - positions(i, :)) ...
                              + c2 * r2 .* (G_best_position - positions(i, :));
                          
            % position update
            positions(i, :) = positions(i, :) + velocities(i, :);
            
            % 4. boundary enforcement
            positions(i, :) = max(positions(i, :), lb);
            positions(i, :) = min(positions(i, :), ub);
        end
    end
    
    %% final results
    best_params = G_best_position;
    best_cost = G_best_cost;
    
    controller = pid(best_params(1), best_params(2), best_params(3));
    closed_loop_sys = feedback(controller * plant, 1);
    
    fprintf('Custom PSO Results: Kp = %.4f | Ki = %.4f | Kd = %.4f | Cost = %.4f\n\n', ...
        best_params(1), best_params(2), best_params(3), best_cost);
        
    figure('Name', 'Convergence: Custom PSO');
    plot(1:num_iterations, cost_history, '-^', 'LineWidth', 2, 'Color', '#D95319');
    title('Learning Curve - Custom Particle Swarm');
    xlabel('Iteration');
    ylabel('Best Global Cost (ITAE)');
    grid on;
end