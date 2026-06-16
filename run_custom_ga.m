function [best_params, best_cost, closed_loop_sys] = run_custom_ga(plant, num_vars, lb, ub)
    disp('--- Running Custom Genetic Algorithm ---');
    
    % Algorithm parameters
    pop_size = 50;
    num_generations = 40;
    mutation_prob = 0.15; 
    tournament_size = 3;  
    
    % 1 population initialization
    population = zeros(pop_size, num_vars);
    for j = 1:num_vars
        population(:, j) = lb(j) + rand(pop_size, 1) * (ub(j) - lb(j));
    end
    
    cost_history = zeros(num_generations, 1);
    
    % main evolutionary loop
    for gen = 1:num_generations
        costs = zeros(pop_size, 1);
        
        % 2 evaluation
        for i = 1:pop_size
            costs(i) = AssesmentCriteriaFun(population(i, :), plant);
        end
        
        [costs, sort_indices] = sort(costs);
        population = population(sort_indices, :);
        
        cost_history(gen) = costs(1);
        fprintf('Generation %d | Best cost: %.4f\n', gen, costs(1));
        
        new_population = zeros(pop_size, num_vars);
        
        % 3 elitism
        num_elite = 2;
        new_population(1:num_elite, :) = population(1:num_elite, :);
        
        % 4 selection, crossover, and mutation
        for i = (num_elite + 1):pop_size
            
            % tournament selection
            father_idx = tournament_selection(costs, tournament_size);
            mother_idx = tournament_selection(costs, tournament_size);
            father = population(father_idx, :);
            mother = population(mother_idx, :);
            
            % averaging crossover
            weight = rand();
            child = weight * father + (1 - weight) * mother;
            
            % mutation 
            if rand() < mutation_prob
                mutation_strength = (ub - lb) * 0.1; 
                child = child + randn(1, num_vars) .* mutation_strength;
            end
            
            % boundary enforcement
            child = max(child, lb);
            child = min(child, ub);
            
            new_population(i, :) = child;
        end
        
        population = new_population;
    end
    
    % final results
    for i = 1:pop_size
        costs(i) = AssesmentCriteriaFun(population(i, :), plant);
    end
    [costs, sort_indices] = sort(costs);
    population = population(sort_indices, :);
    
    best_params = population(1, :);
    best_cost = costs(1);
    
    controller = pid(best_params(1), best_params(2), best_params(3));
    closed_loop_sys = feedback(controller * plant, 1);
    
    fprintf('Custom GA Results: Kp = %.4f | Ki = %.4f | Kd = %.4f | Cost = %.4f\n\n', ...
        best_params(1), best_params(2), best_params(3), best_cost);
        
    figure('Name', 'Convergence: Custom GA');
    plot(1:num_generations, cost_history, '-o', 'LineWidth', 2);
    title('Learning Curve - Custom Genetic Algorithm');
    xlabel('Generation');
    ylabel('Best Cost (ITAE)');
    grid on;
end

% helper function for tournament selection
function winner_idx = tournament_selection(costs, tournament_size)
    competitors = randi(length(costs), tournament_size, 1);
    competitor_costs = costs(competitors);
    [~, min_idx] = min(competitor_costs);
    winner_idx = competitors(min_idx);
end