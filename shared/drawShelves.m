function drawShelves(D, L)
% Draw the three shelves and the goal line of the warehouse model.
xl = 8;
fill([L L xl xl], [-D D D -D], [0.3 0.3 0.3], 'EdgeColor', 'none'); hold on
fill([-xl -xl -L -L], [-D D D -D], [0.3 0.3 0.3], 'EdgeColor', 'none', 'HandleVisibility', 'off')
fill([-L -L L L], [3*D xl xl 3*D], [0.3 0.3 0.3], 'EdgeColor', 'none', 'HandleVisibility', 'off')
plot([-xl xl], [-1.5 -1.5], 'g--', 'LineWidth', 1.5)
axis equal; xlim(xl * [-1 1]); ylim([-3 xl]); grid on
xlabel('x (m)'); ylabel('y (m)')
end