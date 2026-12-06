function in = FurutaResetFcn(in, xMin, xMax)
% FURUTARESETFCN
% Randomizes the Furuta pendulum initial conditions
% at the beginning of each RL episode.
%
% State order:
% x = [theta0; omega0; theta1; omega1]

    % Generate uniformly distributed initial states
    x0 = xMin + (xMax - xMin).*rand(4,1);

    % Apply initial states to the simulation
    in = setVariable(in, 'x0_RL', x0);

end