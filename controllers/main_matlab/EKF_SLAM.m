classdef EKF_SLAM < handle
    % Student implementation of the Project 4 EKF-SLAM estimator.
    % x = [X; Y; psi; m1x; m1y; ...; mnx; mny]: pose and landmark positions.
    % u = [xdot; ydot; psidot]: body-frame velocities [m/s, m/s, rad/s].
    % obj refers to this filter; obj.name accesses a property or method.
    properties
        mu  % Estimated state, (3 + 2*n)-by-1; positions [m], heading [rad]
        P   % State estimation error covariance, (3 + 2*n)-by-(3 + 2*n)
        dt  % Timestep [s]
        W   % Process-noise covariance for one timestep, same size as P
        V   % Measurement-noise covariance, (2*n)-by-(2*n)
        n   % Number of landmarks
    end

    methods
        function obj = EKF_SLAM(initMu, initP, dt, W, V, n)
            obj.mu = initMu(:);
            obj.P = initP;
            obj.dt = dt;
            obj.W = W;
            obj.V = V;
            obj.n = n;
        end

        function xNext = f(obj, x, u) %#ok<INUSD>
            robot_state = x(1:3); %#ok<NASGU> % [X; Y; psi]
            landmark_positions = reshape(x(4:end), 2, obj.n); %#ok<NASGU>
            % landmark_positions(:, j) = [mjx; mjy], in world coordinates.

            % TODO: implement the nonlinear motion model from Equation (2).
            % Preserve the static landmark states and wrap only heading.
            xNext = x;
        end

        function y = h(obj, x)
            robot_state = x(1:3); %#ok<NASGU> % [X; Y; psi]
            landmark_positions = reshape(x(4:end), 2, obj.n); %#ok<NASGU>
            % landmark_positions(:, j) = [mjx; mjy], in world coordinates.

            % TODO: implement the stacked n ranges followed by n bearings.
            y = zeros(2 * obj.n, 1);
        end

        function F = computeF(obj, x, u) %#ok<INUSD>
            robot_state = x(1:3); %#ok<NASGU> % [X; Y; psi]
            landmark_positions = reshape(x(4:end), 2, obj.n); %#ok<NASGU>
            % landmark_positions(:, j) = [mjx; mjy], in world coordinates.

            % TODO: implement the full (3 + 2*n)-state motion Jacobian.
            F = eye(3 + 2 * obj.n);
        end

        function H = computeH(obj, x)
            robot_state = x(1:3); %#ok<NASGU> % [X; Y; psi]
            landmark_positions = reshape(x(4:end), 2, obj.n); %#ok<NASGU>
            % landmark_positions(:, j) = [mjx; mjy], in world coordinates.

            % TODO: implement the 2*n by (3 + 2*n) measurement Jacobian.
            H = zeros(2 * obj.n, 3 + 2 * obj.n);
        end

        function [mu, P] = predictAndCorrect(obj, y, u) %#ok<INUSD>
            % y = [range1; ...; rangeN; bearing1; ...; bearingN] [m; rad].
            % u contains the velocities for the preceding timestep.
            estimated_state = obj.mu;
            state_covariance = obj.P;
            process_noise_covariance = obj.W; %#ok<NASGU>
            measurement_noise_covariance = obj.V; %#ok<NASGU>
            number_of_landmarks = obj.n; %#ok<NASGU>

            % Example method calls (obj is supplied automatically):
            % F = obj.computeF(estimated_state, u);  % Motion Jacobian
            % predicted_state = obj.f(estimated_state, u);
            % H = obj.computeH(predicted_state);    % Measurement Jacobian
            % predicted_measurement = obj.h(predicted_state);

            % TODO: implement EKF prediction followed by correction. Wrap
            % only the bearing innovations and the estimated heading.
            mu = estimated_state;  % Replace with the corrected state.
            P = state_covariance;  % Replace with the corrected covariance.
            % Save the completed update for the next call:
            obj.mu = mu;
            obj.P = P;
        end
    end
end
