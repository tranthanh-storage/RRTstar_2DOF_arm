classdef CGeometricConfigWorld < handle
    %CGeometricConfigWorld Class for representing the robot's configuration
    %space in a geometric planning setup.
    
    properties
        mAlphaMax
        mAlphaMin
        mBetaMax
        mBetaMin
        mObstacles
    end
    
    methods
        %% Constructor
        function obj = CGeometricConfigWorld(alpha_max,...
                                             alpha_min,...
                                             beta_max,...
                                             beta_min)
            obj.mAlphaMax    = alpha_max;
            obj.mAlphaMin    = alpha_min;
            obj.mBetaMax     = beta_max;
            obj.mBetaMin     = beta_min;
            obj.mObstacles   = {};
        end    
        %% Add Obstacle
        function addObstacle(obj, obs)
            if(obs.NumRegions > 1)
                obs_arr = obs.regions;
                for n = 1:length(obs_arr)
                    obj.mObstacles{end+1,1} = obs_arr(n);
                end
            else
                obj.mObstacles{end+1,1} = obs;
            end
        end
        %% Draw
        function draw(obj)
            % Boundaries
            smin = obj.mBetaMin;
            smax = obj.mBetaMax;
            pmin = obj.mAlphaMin;
            pmax = obj.mAlphaMax;
            bd   = 0.1;
            leftborder  = polyshape([smin-bd, smin-bd, smin, smin],...
                                    [pmin-bd, pmax+bd, pmax+bd, pmin-bd]);
            rightborder = polyshape([smax+bd, smax+bd, smax, smax],...
                                    [pmin-bd, pmax+bd, pmax+bd, pmin-bd]);
            topborder   = polyshape([smin, smin, smax, smax],...
                                    [pmax, pmax+bd, pmax+bd, pmax]);
            botborder   = polyshape([smin, smin, smax, smax],...
                                    [pmin, pmin-bd, pmin-bd, pmin]);
            borders = [leftborder, rightborder, topborder, botborder];
            for k = 1:length(borders)
                obs = borders(k);
                p   = plot(obs); hold on;
                p.FaceAlpha = 0.8;
                p.FaceColor = [0.1,0.1,0.1];
                p.EdgeAlpha = 0.8;
                p.EdgeColor = [0.1,0.1,0.1];
            end
            % Obstacles
            for k = 1:length(obj.mObstacles)
                obs = obj.mObstacles{k,1};
                p   = plot(obs); hold on;
                p.FaceAlpha = 0.8;
                p.FaceColor = [0.1,0.1,0.1];
            end
            % Fix Figure
            xlim([smin-bd/2, smax+bd/2]);
            ylim([pmin-bd/2, pmax+bd/2]);
            ylabel('\theta_2 [rad]');
            xlabel('\theta_1 [rad]');
            title('World in C-Space');
            grid on;
            ax = gca();
            ax.LineWidth = 2;
            ax.FontSize = 16;
        end
        %% Check Constraint Violation
        function inViolation = checkOutputConstraintViolation(obj, y)
            ymax = [obj.mAlphaMax; obj.mBetaMax];
            ymin = [obj.mAlphaMin; obj.mBetaMin];
            u_upper = sum(y > ymax);
            u_lower = sum(y < ymin);
            inViolation = (u_upper + u_lower) > 0;
        end
        %% Check Configuration Collision
        function inCollision = checkConfigCollision(obj, y)
            inCollision = false;
            % Point Coordinates
            xp = y(1,1);
            yp = y(2,1);
            for k = 1:length(obj.mObstacles)
                 obs = obj.mObstacles{k,1};
                 xv  = obs.Vertices(:,1)';
                 yv  = obs.Vertices(:,2)';
                 [in,on] = inpolygon(xp,yp,xv,yv);
                 if(in || on)
                     inCollision = true;
                     break;
                 end
            end
        end
        %% Check Line Collision
        function inCollision = checkLineCollision(obj, y1, y2)
            inCollision      = false;
            % Line Coordinates
            xline = [y1(1,1), y2(1,1)];
            yline = [y1(2,1), y2(2,1)];
            for k = 1:length(obj.mObstacles)
                obs = obj.mObstacles{k,1};
                [xi,yi] = polyxpoly(xline,yline,obs.Vertices(:,1)',obs.Vertices(:,2)');
                if(isempty(xi) == false)
                    inCollision = true;
                    break;
                end
            end
        end
        %% Random Configuration Samples
        function Y = randomConfigurationSamples(obj, K)
            % Allocate
            Ys  = rand(2, 2*K);
            Y   = zeros(2,K);

            % Scaling
            ymin  = [obj.mAlphaMin; obj.mBetaMin];
            ymax  = [obj.mAlphaMax; obj.mBetaMax];
            ygain = ymax - ymin;
            idx = 1;
            for k = 1:2*K
                % Random sample from 0-1 interval
                y      = Ys(:, k);
                % Scale into configuration space
                y      = ygain.*y + ymin;
                % Check whether it is in free C-space
                if(obj.checkConfigCollision(y))
                    continue;
                end
                % Add to sample matrix
                Y(:,idx) = y;
                idx      = idx + 1;
                if(idx == K)
                    break;
                end
            end
        end
    end
end

