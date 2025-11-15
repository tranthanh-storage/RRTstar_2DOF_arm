classdef CRealWorld < handle
    properties
        mLink1Poly
        mLink2Poly
        mObstacles
    end
    
    methods
        function obj = CRealWorld(link1poly, link2poly)
            obj.mLink1Poly = link1poly;
            obj.mLink2Poly = link2poly;
            obj.mObstacles = cell(0,0);
        end
        function drawWorld(obj)
            % Length of Links
            l_link_1 = max(obj.mLink1Poly.Vertices(:,2)) - ...
                       min(obj.mLink1Poly.Vertices(:,2));
            l_link_2 = max(obj.mLink2Poly.Vertices(:,2)) - ...
                       min(obj.mLink2Poly.Vertices(:,2));
            l_total  = l_link_1 + l_link_2;
            
            % Draw Border
            x_border = 1.02*l_total*[-1, -1, 1, 1, -1];
            y_border = 1.02*l_total*[-1, 1, 1, -1, -1];
            plot(x_border, y_border, '-', 'LineWidth', 6, 'Color', 0.3*ones(1,3)); hold on;
            xlim(1.1*l_total*[-1, 1]);
            ylim(1.1*l_total*[-1, 1]);
            % Draw Obstacles
            for k = 1:length(obj.mObstacles)
                obs = obj.mObstacles{k};
                p_obs = plot(obs);
                p_obs.FaceAlpha = 0.8;
                p_obs.FaceColor = 0.3*ones(1,3);
            end
            % Labels
            xlabel('x coordinate [m]');
            ylabel('z coordinate [m]');
            title('Real World');
            daspect([1,1,1]);
        end
        function [p1, p2] = drawRobot(obj, alpha, beta, col)
            % First Link
            l1 = rotate(obj.mLink1Poly, rad2deg(alpha), [0, 0]);
            p1 = plot(l1);
            % Second Link
            l_link_1 = max(obj.mLink1Poly.Vertices(:,2)) - ...
                       min(obj.mLink1Poly.Vertices(:,2));
            l2 = rotate(obj.mLink2Poly, rad2deg(alpha), [0, 0]);
            l2 = rotate(l2, rad2deg(beta), [sin(-alpha), cos(alpha)]*l_link_1);
            p2 = plot(l2);
            
            % Configure Plots
            p1.FaceAlpha = 0.8;
            p2.FaceAlpha = 0.8;
            if(nargin > 3)
                p1.FaceColor = col;
                p2.FaceColor = col;
            else
                p2.FaceColor = p1.FaceColor;
            end
        end
        function addObstacle(obj, obs)
            obj.mObstacles{end+1,1} = obs;
        end
        %% Check Configuration Collision
        function isInCollision = checkConfigurationInCollision(obj, y)
            % Angles
            alpha = y(1);
            beta  = y(2);
            % First Link
            l1 = rotate(obj.mLink1Poly, rad2deg(alpha), [0, 0]);
            % Second Link
            l_link_1 = max(obj.mLink1Poly.Vertices(:,2)) - ...
                       min(obj.mLink1Poly.Vertices(:,2));
            l2 = rotate(obj.mLink2Poly, rad2deg(alpha), [0, 0]);
            l2 = rotate(l2, rad2deg(beta), [sin(-alpha), cos(alpha)]*l_link_1);
            
            % Iterate Obstacles
            isInCollision = false;
            for k = 1:length(obj.mObstacles)
                obs = obj.mObstacles{k,1};
                tmp = intersect(l1, obs);
                if(tmp.NumRegions > 0)
                    isInCollision = true;
                    break;
                end
                tmp = intersect(l2, obs);
                if(tmp.NumRegions > 0)
                    isInCollision = true;
                    break;
                end
            end
        end
    end
end

