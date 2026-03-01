function move_forward(legs, opt, body_patch, forward_step, L, W, qcycle, path_sequence,v)
    
    
    k = 1;
   %% Use opt.movie if available
    if ~isempty(opt.movie)
        A = Animate(opt.movie); 
    end
 %% path_sequence is a cell array of structs with type 'move' or 'turn'
    turn_angle = 45;
    pose = eye(4);  % Initial robot pose (identity matrix) - make sure it's 4x4
    
    for step_idx = 1:length(path_sequence)
        action = path_sequence{step_idx};
        
        if strcmp(action.type, 'move')
            % Move forward by a specified distance (in cm)
            if action.value == turn_angle
                % If action value matches turn angle, call rotate without capturing return value
                rotate(pose, path_sequence, legs, body_patch, L, W, qcycle, k, opt);
                
                % Update k after rotation (optional, depends on implementation)
                k = mod(k + round(turn_angle), size(qcycle, 1));
                if k == 0
                    k = size(qcycle, 1);
                end
            else
                % Move forward by specified distance (in cm)
                target_distance = action.value / 100; % convert cm to meters
                nsteps = ceil(target_distance / forward_step);
                
                for i = 1:nsteps
                    % Get current orientation
                    current_angle = atan2(pose(2,1), pose(1,1));
                    
                    % Direction vector based on current orientation
                    direction = [cos(current_angle), sin(current_angle), 0];
                    
                    % Create translation matrix for this step in the current direction
                    step_vector = direction * forward_step;
                    pose(1:3, 4) = pose(1:3, 4) + step_vector';  % Move in current direction
                    
                    % Update visualization
                    update_body_patch(pose, body_patch, L, W);
                    update_leg_bases(legs, pose, L, W);
                    animate_legs(legs, qcycle, k);
                    
                    drawnow limitrate;
                    pause(0.005);
                    
                    if ~isempty(opt.movie)
                        A.add();
                    end
                    
                    k = k + 1;
                    if k > size(qcycle, 1)
                        k = 1;
                    end
                end
            end
        elseif strcmp(action.type, 'turn')
            % Handle turn directly without capturing return value
            rotate(pose, {action}, legs, body_patch, L, W, qcycle, k, opt,v);
            
            % Update k after rotation (optional, depends on implementation)
            k = mod(k + round(action.value), size(qcycle, 1));
            if k == 0
                k = size(qcycle, 1);
            end
        end
    end
    
    % Finalize animation if movie option is enabled
    if ~isempty(opt.movie)
        A.close();
    end
    
   %%  helper functions 
    function update_body_patch(tform, body_patch, L, W)
        % Update robot body position using a transformation matrix
        body_local = [0 0 0; -L 0 0; -L -W 0; 0 -W 0]';
        body_world = homtrans(tform, body_local);
        set(body_patch, ...
            'XData', body_world(1, :), ...
            'YData', body_world(2, :), ...
            'ZData', body_world(3, :));
    end
    
    function update_leg_bases(legs, base_pose, L, W)
        % Update the base pose of each leg based on the current robot pose
        legs(1).base = base_pose;
        legs(2).base = base_pose * transl(-L, 0, 0);
        legs(3).base = base_pose * transl(-L, -W, 0) * trotz(pi);
        legs(4).base = base_pose * transl(0, -W, 0) * trotz(pi);
    end
    
    function animate_legs(legs, qcycle, k)


        % Animate each leg with a phase offset
        legs(1).animate(gait(qcycle, k, 0, 0));
        legs(2).animate(gait(qcycle, k, 100, 0));
        legs(3).animate(gait(qcycle, k, 200, 1));
        legs(4).animate(gait(qcycle, k, 300, 1));
        frame = getframe(gcf);
        writeVideo(v, frame);
    end
  

end