function drawRobot(x, y, theta, h, w)
% Outline of the robot rectangle (length h along the heading, width w) at pose (x, y, theta).
c = [h -h -h h; w w -w -w] / 2;
R = [cos(theta) -sin(theta); sin(theta) cos(theta)];
p = R * c + [x; y];
patch(p(1, :), p(2, :), [0 0.75 0], 'FaceAlpha', 0.35, 'EdgeColor', [0 0.4 0], 'LineWidth', 1.2)
plot([x, x + 0.5 * h * cos(theta)], [y, y + 0.5 * h * sin(theta)], 'k-', 'LineWidth', 1.5, 'HandleVisibility', 'off')
end