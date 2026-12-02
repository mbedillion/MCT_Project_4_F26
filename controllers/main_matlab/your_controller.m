classdef your_controller < BaseController
    % Project 4 student template: controller plus EKF-SLAM integration.
    % BaseController provides the reference trajectory, Webots sensor
    % handles, and getStates(). This class adds the EKF-SLAM estimator and
    % the lateral and longitudinal controllers.
    properties
        lr = 0.82              % center of gravity to rear axle (m)
        lf = 1.18              % center of gravity to front axle (m)
        Ca = 20000             % tire cornering stiffness
        Iz = 3004.5            % yaw moment of inertia (kg*m^2)
        m = 1000               % vehicle mass (kg)
        g = 9.81               % gravitational acceleration (m/s^2)
        counter = 0            % 0 before the EKF is initialized
        map                    % fixed simulated landmark coordinates
        n                      % number of landmarks
        slam                   % EKF_SLAM object
        previousU = [0; 0; 0] % previous [xdot; ydot; psidot]
    end

    methods
        function obj = your_controller(trajectory)
            % Store the reference trajectory through BaseController.
            % The fixed random seed makes simulated measurement noise
            % repeatable between runs.
            obj@BaseController(trajectory);
            rng(99, 'twister');
        end

        function [delT, X, Y, xdot, ydot, psi, psidot] = getEstimatedStates(obj, timestep, useSlam)
            % Read the Webots state and run one EKF step.
            %
            % timestep : Webots basic time step in milliseconds
            % useSlam  : when true, return the EKF pose instead of the
            %            Webots pose after the estimator is initialized
            % delT     : time step in seconds
            % X, Y     : global vehicle position
            % xdot, ydot : body-frame vehicle velocities
            % psi      : vehicle heading in radians
            % psidot   : vehicle yaw rate in radians per second
            [delT, X, Y, xdot, ydot, psi, psidot] = obj.getStates(timestep);
            if obj.counter == 0
                % Create the 7-by-7 map and initialize the EKF once.
                % obj.map is ordered [mx1; my1; mx2; my2; ...].
                [mapX, mapY] = meshgrid(linspace(-120, 450, 7), linspace(-350, 50, 7));
                obj.map = reshape([mapX(:), mapY(:)]', [], 1);
                obj.n = numel(obj.map) / 2;

                % The EKF state is ordered
                % [X; Y; psi; mx1; my1; ...; mxn; myn]. The vehicle pose
                % starts with a small offset from the Webots pose.
                initialMean = [X + 0.5; Y - 0.5; psi - 0.02; obj.map];

                % P stores uncertainty in the complete vehicle-and-map
                % state. W adds process noise only to the moving vehicle;
                % the landmark states are static.
                initialCovariance = eye(3 + 2 * obj.n);
                processNoise = zeros(3 + 2 * obj.n);
                processNoise(1:3, 1:3) = delT^2 * 0.1 * eye(3);

                % V follows the measurement order used by h(): first all
                % n ranges, then all n bearings.
                observationNoise = 0.1 * eye(2 * obj.n);
                observationNoise(obj.n + 1:end, obj.n + 1:end) = 0.01 * eye(obj.n);

                obj.slam = EKF_SLAM(initialMean, initialCovariance, delT, ...
                    processNoise, observationNoise, obj.n);
                obj.counter = 1;
            else
                % Generate measurements from the simulator pose, then use
                % the previous motion input for the EKF prediction.
                measurements = obj.computeMeasurements(X, Y, psi);
                [estimate, ~] = obj.slam.predictAndCorrect(measurements, obj.previousU);
                if useSlam
                    % Replace the measured pose with the EKF pose estimate.
                    X = estimate(1); Y = estimate(2); psi = estimate(3);
                end
            end

            % predictAndCorrect() needs the motion that occurred between
            % the previous state and the next measurement, so save this
            % input for the following call.
            obj.previousU = [xdot; ydot; psidot];
        end

        function y = computeMeasurements(obj, X, Y, psi)
            % Generate simulated landmark measurements from the Webots pose.
            %
            % obj.map contains the actual simulated landmark locations.
            % y is ordered [range1; ...; rangeN; bearing1; ...; bearingN].
            % Bearings are measured relative to the vehicle heading.
            landmarks = reshape(obj.map, 2, [])';
            offsets = landmarks - [X, Y];
            ranges = sqrt(sum(offsets .^ 2, 2));
            bearings = wrapToPi(atan2(offsets(:, 2), offsets(:, 1)) - psi);

            % Add repeatable zero-mean Gaussian noise with covariance V.
            noise = chol(obj.slam.V, 'lower') * randn(2 * obj.n, 1);
            y = [ranges; bearings] + noise;
        end

        function [X, Y, xdot, ydot, psi, psidot, F, delta] = update(obj, timestep)
            % Run once per Webots time step.
            %
            % The controller uses the EKF pose estimate together with the
            % measured velocities. It must return longitudinal force F and
            % steering angle delta, along with the states used for grading
            % and plotting.
            [delT, X, Y, xdot, ydot, psi, psidot] = ...
                obj.getEstimatedStates(timestep, true); %#ok<ASGLU>

            % trajectory is an N-by-2 array of reference [X, Y] points.
            trajectory = obj.trajectory; %#ok<NASGU>

            % ---------------|Lateral Controller|-------------------------
            % Reuse or refine your controller from Project 3. Assign delta.
            delta = 0;

            % ---------------|Longitudinal Controller|--------------------
            % Reuse or refine your controller from Project 3. Assign F.
            F = 0;
        end
    end
end
