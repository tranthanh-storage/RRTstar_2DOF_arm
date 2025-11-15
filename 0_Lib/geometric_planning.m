function [success_flag, tree, path] = geometric_planning(y_I, y_G, world, distance_func, K, goal_check_probability)
%GEOMETRIC_EXPLORATION Performs geometric exploration by RRT for K
%iterations.

    % Init
    success_flag = false;
    path         = -1;

    % Create Samples
    Y = world.randomConfigurationSamples(K);
    
    % Root Node
    root_node = CGeometricNode(y_I, -1);
    root_node.mCost = 0;
    
    % Nearest Map
    nearest_map = CGeometricNearestMap(root_node, distance_func);
    rewire_radius = 1.5;
    % Iterate
    nbrNodes = 0;
    for k = 1:K
        % Fetch Sample
        y = Y(:, k);
        % Test Goal State
        coin = rand(1,1);
        if(coin > goal_check_probability)
            coin_flag = true;
            y = y_G;
        else
            coin_flag = false;
        end
        % Get Nearest
        nearest_node = nearest_map.getNearest(y);
        % Check Collision
        inCollision = world.checkLineCollision(nearest_node.mY, y);
        if(inCollision)
            continue;
        end

        % Choose best parent
        neighbors = nearest_map.getAllNodesWithinRadius(y, rewire_radius);

        best_parent = nearest_node;
        best_cost = nearest_node.mCost + distance_func(nearest_node.mY,y);

        for i = 1:length(neighbors)
            nb = neighbors(i);
            temp_cost = nb.mCost + distance_func(nb.mY,y);

            if temp_cost < best_cost
                if ~world.checkLineCollision(nb.mY,y)
                    best_parent = nb;
                    best_cost = temp_cost;
                end
            end
        end



        % Add to Tree
        new_node = best_parent.addChild(y);
        new_node.mCost = best_cost;
        % Add to Nearest Map
        nearest_map.addNode(new_node);
        % Check number of nodes
        for i = 1:length(neighbors)
            nb = neighbors(i);
            if nb == best_parent, continue;end

            new_cost = new_node.mCost + distance_func(new_node.mY, nb.mY);

            if new_cost < nb.mCost
                if ~world.checkLineCollision(new_node.mY, nb.mY)

                    nb.reconnectParent(new_node);
                    nb.mCost = new_cost;

                    queue = nb.mChildren;
                    while ~isempty(queue)
                        child = queue{1};
                        queue(1) = [];
                        child.mCost = child.mParent.mCost + distance_func(child.mParent.mY, child.mY);
                        queue = [queue; child.mChildren];
                    end
                end
            end

        
        
        nbrNodes = nbrNodes + 1;
        if(nbrNodes == K)
            break;
        end
        % Check for Planning Success
        if(coin_flag == true)
            success_flag = true;
            path = new_node.mY;
            current_node = new_node;
            while(1)
                current_node = current_node.mParent;
                path(:, end+1) = current_node.mY;
                if(current_node.mParent == -1)
                    break;
                end
            end
            path = fliplr(path);
            break;
        end
    end
    % Return
    tree = root_node;
end

