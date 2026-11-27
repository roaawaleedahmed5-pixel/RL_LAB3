function [Q, returns, Qhist] = toyQLearningCustom(epsilon, gamma, p)

positions = -5:5;
Q = zeros(numel(positions), 2);

alpha = 0.5;
maxSteps = 20;
numEpisodes = 1000;

returns = zeros(1, numEpisodes);
Qhist = zeros(numel(positions), 2, numEpisodes);

for ep = 1:numEpisodes

    s = randi([-5 5]);
    if s == 0, s = 5; end
    G = 0;

    for k = 1:maxSteps

        idx = s + 6;

        % Choose action
        if rand < epsilon
            a = randi(2);
        else
            [~, a] = max(Q(idx, :));
        end

        % Movement with slip
        move = 2*a - 3;

        if rand < p
            move = -move;
        end

        sNext = max(-5, min(5, s + move));

        % Reward
        done = sNext == 0;
        r = -1 + 11*done;

        % Q-learning update
        target = r + ~done*gamma*max(Q(sNext+6,:));
        Q(idx,a) = Q(idx,a) + alpha*(target-Q(idx,a));

        G = G + r;
        s = sNext;

        if done, break; end
    end

    returns(ep) = G;
    Qhist(:,:,ep) = Q;
end
end