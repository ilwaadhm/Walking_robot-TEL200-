function rotate(pose, path_sequence, legs, body_patch, L, W, qcycle, k, opt, v)
    %% Function to rotate a quadruped robot
    
    cycle_length = size(qcycle, 1);
    current_pose = pose;

    for i = 1:length(path_sequence)
        sequence = path_sequence{i};
        
        if strcmp(sequence.type, 'turn')
            target_angle_change = sequence.value * (pi/180);  % radians
            angle_turned = 0;
            turn_step = 1 * (pi/180);  % radians per step
            
            while abs(angle_turned) < abs(target_angle_change)
                angle_step = sign(target_angle_change) * min(turn_step, abs(target_angle_change - angle_turned));

                rot_step = [cos(angle_step), -sin(angle_step), 0;
                            sin(angle_step),  cos(angle_step), 0;
                            0,               0,              1];

                tform_step = eye(4);
                tform_step(1:3, 1:3) = rot_step;

                tform_to_origin = eye(4);
                tform_to_origin(1:3, 4) = -current_pose(1:3, 4);

                tform_from_origin = eye(4);
                tform_from_origin(1:3, 4) = current_pose(1:3, 4);

                current_pose = tform_from_origin * tform_step * tform_to_origin * current_pose;

                update_robot_visualization(current_pose, legs, body_patch, L, W, qcycle, k, cycle_length, v);

                angle_turned = angle_turned + angle_step;
                k = k + 1;
                if k > cycle_length
                    k = 1;
                end

                drawnow;
                pause(0.01);
            end

            pose = current_pose;
            break;
        end
    end

    if ~isempty(opt.movie)
        v.close();
    end
end
%%  helper functions 
function update_robot_visualization(pose, legs, body_patch, L, W, qcycle, k, cycle_length, v)
    k = max(1, min(k, cycle_length));

    leg_offsets = [0, round(cycle_length/2), round(cycle_length/4), round(3*cycle_length/4)];
    leg_reversed = [false, false, true, true];

    body_corners_local = [0 0 0;
                          -L 0 0;
                          -L -W 0;
                          0 -W 0];

    body_corners_global = zeros(4, 3);
    for i = 1:4
        corner_hom = pose * [body_corners_local(i,:), 1]';
        body_corners_global(i,:) = corner_hom(1:3)';
    end

    set(body_patch, 'XData', body_corners_global(:,1), ...
                    'YData', body_corners_global(:,2), ...
                    'ZData', body_corners_global(:,3));

    for i = 1:4
        switch i
            case 1
                leg_base = pose;
            case 2
                leg_base = pose * transl(-L, 0, 0);
            case 3
                leg_base = pose * transl(-L, -W, 0) * trotz(pi);
            case 4
                leg_base = pose * transl(0, -W, 0) * trotz(pi);
        end

        legs(i).base = leg_base;

        leg_k = mod(k + leg_offsets(i) - 1, cycle_length) + 1;
        leg_k = max(1, min(leg_k, cycle_length));
        q = qcycle(leg_k, :);

        if leg_reversed(i)
            q(1) = -q(1);
            q(3) = -q(3);
        end

        legs(i).animate(q);
    end

    %% Only record frame if VideoWriter is active
    if ~isempty(v)
        frame = getframe(gcf);
        writeVideo(v, frame);
    end
end
