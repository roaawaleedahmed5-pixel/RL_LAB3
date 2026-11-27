clear; clc; close all;
% Repository layout: shared inputs on path; outputs in this task's results folder.
taskDir = fileparts(mfilename('fullpath'));
repoDir = fileparts(taskDir);
addpath(fullfile(repoDir,'ta_files'),fullfile(repoDir,'shared'));
cd(fullfile(taskDir,'results'));


epsilonValues = [0 0.1 0.3];
gammaValues = [0.5 0.9];

p = 0.13;
seed = 124;
numAgents = 20;

positions = -5:5;
valid = positions ~= 0;

% Correct actions: 1 = left, 2 = right
correctActions = [2 2 2 2 2 0 1 1 1 1 1]';

Results = [];

for epsilon = epsilonValues
    for gamma = gammaValues

        episodesNeeded = nan(numAgents,1);

        for run = 1:numAgents

            rng(seed + run - 1);

            [~,~,Qhist] = ...
                toyQLearningCustom(epsilon,gamma,p);

            for ep = 1:size(Qhist,3)

                [~,policy] = max(Qhist(:,:,ep),[],2);

                if all(policy(valid) == correctActions(valid))
                    episodesNeeded(run) = ep;
                    break;
                end

            end
        end

        Results = [Results;
            epsilon, gamma, ...
            median(episodesNeeded,'omitnan'), ...
            min(episodesNeeded,[],'omitnan'), ...
            max(episodesNeeded,[],'omitnan'), ...
            sum(isnan(episodesNeeded))];
    end
end

T = array2table(Results,'VariableNames', ...
    {'Epsilon','Gamma','Median','Minimum', ...
    'Maximum','NotConverged'});

disp(T)

%% Slip comparison

rng(124);
Q_noSlip = toyQLearningCustom(0.1,0.9,0);

rng(124);
Q_slip = toyQLearningCustom(0.1,0.9,0.13);

T_slip = table(positions', ...
    Q_noSlip(:,1), Q_noSlip(:,2), ...
    Q_slip(:,1), Q_slip(:,2), ...
    'VariableNames', ...
    {'Position','NoSlip_Left','NoSlip_Right', ...
    'Slip_Left','Slip_Right'});

disp(T_slip)

%% Discount comparison

rng(124);
Q05 = toyQLearningCustom(0.1,0.5,p);

rng(124);
Q09 = toyQLearningCustom(0.1,0.9,p);

margin05 = abs(Q05(:,1)-Q05(:,2));
margin09 = abs(Q09(:,1)-Q09(:,2));

figure;
bar(positions,[margin05 margin09]);

xlabel('Position');
ylabel('Q-value margin');
legend('Gamma = 0.5','Gamma = 0.9');
title('Effect of Discount Factor on Margin');
grid on;

%% Save results
writetable(T,'Task1_TrainingSummary.csv');
writetable(T_slip,'Task1_SlipComparison.csv');
exportgraphics(gcf,'Task1_GammaMargin.png','Resolution',200);
save('Task1_Results.mat','T','T_slip','Q05','Q09','margin05','margin09');
