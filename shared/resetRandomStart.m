function in = resetRandomStart(in)
% Random start state inside the free region beside the shelves.
side = sign(rand - 0.5);                                   % left or right of the gap
in = resetToState(in, side * (2.5 + 2 * rand), 2.7 + 0.6 * rand, pi * (2 * rand - 1), 0.5 * rand, 0.4 * rand - 0.2);
end
