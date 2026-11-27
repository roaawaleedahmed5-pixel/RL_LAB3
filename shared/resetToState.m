function in = resetToState(in, x0, y0, theta0, v0, w0)
% Start the next simulation from a given state (model-workspace variables).
in = in.setVariable('x0', x0, 'Workspace', 'whrobot');
in = in.setVariable('y0', y0, 'Workspace', 'whrobot');
in = in.setVariable('theta0', max(min(theta0, pi), -pi + 1e-6), 'Workspace', 'whrobot');  % integrator limited to +/- pi
in = in.setVariable('v0', v0, 'Workspace', 'whrobot');
in = in.setVariable('w0', w0, 'Workspace', 'whrobot');
end