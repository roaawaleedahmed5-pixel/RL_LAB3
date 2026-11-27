%% Task 4 - Model mismatch | ID 2300124
function Task4
clc; close all;
% Repository layout: shared inputs on path; outputs in this task's results folder.
taskDir = fileparts(mfilename('fullpath'));
repoDir = fileparts(taskDir);
addpath(fullfile(repoDir,'ta_files'),fullfile(repoDir,'shared'));
cd(fullfile(taskDir,'results'));

resume = true;
load('robotmodel.mat','agent','env');
load_system('whrobot');
mws = get_param('whrobot','ModelWorkspace');
m0 = getVariable(mws,'m'); D = getVariable(mws,'D'); L = getVariable(mws,'L');
dt = getVariable(mws,'dt');
originalVis = get_param('whrobot/visualization','Commented');
originalUpper = get_param('whrobot/Saturation','UpperLimit');
originalLower = get_param('whrobot/Saturation','LowerLimit');
cleanup = onCleanup(@() restoreModel(mws,m0,originalUpper,originalLower,originalVis));
set_param('whrobot/visualization','Commented','on');
env.UseFastRestart = 'off';
opts = rlSimulationOptions('MaxSteps',120);

%% Generate the same 30 starts for all conditions (TA distribution)
rng(124); N = 30; Starts = zeros(N,5);
for k = 1:N
    side = sign(rand-0.5);
    Starts(k,:) = [side*(2.5+2*rand), 2.7+0.6*rand, ...
        pi*(2*rand-1), 0.5*rand, 0.4*rand-0.2];
end
save('Task4_Starts.mat','Starts'); % reuse in Task 5
Condition = ["Mass x0.5";"Mass x1 (baseline)";"Mass x2";"Mass x3";"Mass x4"; ...
    "Motor +/-0.7";"Motor +/-0.5";"Motor +/-0.3"];
MassScale = [0.5;1;2;3;4;1;1;1];
MotorLimit = [1;1;1;1;1;0.7;0.5;0.3];
C = numel(Condition);
Outcome = strings(N,C); Times = nan(N,C);
Paths = cell(N,C); Actions = cell(N,C); ActionTimes = cell(N,C);
checkpoint = 'Task4_Checkpoint.mat';
if resume && isfile(checkpoint)
    old = load(checkpoint);
    assert(isequal(old.Starts,Starts) && isequal(old.MassScale,MassScale) && ...
        isequal(old.MotorLimit,MotorLimit) && isequal(old.m0,m0), ...
        'Checkpoint settings differ; set resume=false to restart.');
    Outcome=old.Outcome; Times=old.Times; Paths=old.Paths;
    Actions=old.Actions; ActionTimes=old.ActionTimes;
end

%% Evaluate all conditions (240 episodes)
% Set model parameters once per condition; reset callback only sets initial states.
for c = 1:C
    assignin(mws,'m',m0*MassScale(c));
    set_param('whrobot/Saturation','UpperLimit',num2str(MotorLimit(c)), ...
        'LowerLimit',num2str(-MotorLimit(c)));
    for k = 1:N
        if strlength(Outcome(k,c))>0, continue; end
        q = Starts(k,:);
        env.ResetFcn = @(in) resetToState(in,q(1),q(2),q(3),q(4),q(5));
        ep = sim(agent,env,opts);
        Paths{k,c} = reshape(ep.Observation.obs1.Data,6,[]);
        % The agent log contains requested normalized actions, before saturation.
        names = fieldnames(ep.Action);
        ac = ep.Action.(names{1});
        Actions{k,c} = reshape(ac.Data,2,[]);
        ActionTimes{k,c} = ac.Time(:);
        Outcome(k,c) = classifyEpisode(ep);
        if Outcome(k,c)=="success", Times(k,c)=numel(ep.Reward.Data)*dt; end
        save('Task4_checkpoint_tmp.mat','Starts','MassScale','MotorLimit','m0', ...
            'Outcome','Times','Paths','Actions','ActionTimes');
        movefile('Task4_checkpoint_tmp.mat',checkpoint,'f');
        fprintf('%d/%d | %s | Start %d | %s\n',nnz(strlength(Outcome)>0),N*C, ...
            char(Condition(c)),k,char(Outcome(k,c)));
    end
end

%% Summary and comparison
Successes = sum(Outcome=="success",1)';
Crashes = sum(Outcome=="crash",1)';
Timeouts = sum(Outcome=="timeout",1)';
SuccessRate_pct = 100*Successes/N;
MeanTime_s = mean(Times,1,'omitnan')';
Summary = table(Condition,MassScale,MotorLimit,Successes,Crashes,Timeouts,SuccessRate_pct,MeanTime_s);
disp(Summary); writetable(Summary,'Task4_Summary.csv');
figure('Name','Model mismatch','Color','w');
tiledlayout(2,1);
nexttile; bar([Successes Crashes Timeouts],'stacked');
xticks(1:C); xticklabels(Condition); xtickangle(20); ylabel('Episodes');
legend('Success','Crash','Timeout','Location','best'); grid on;
nexttile; bar(MeanTime_s); xticks(1:C); xticklabels(Condition); xtickangle(20);
ylabel('Mean time to goal (s)'); grid on;
sgtitle('Robustness to model mismatch');
exportgraphics(gcf,'Task4_Comparison.png','Resolution',200);

%% Show a crash from the worst condition (if available)
% Rank by fewest successes, then most crashes.
[~,order] = sortrows([Successes,-Crashes],[1 2]);
worst = order(1); c = worst;
k = find(Outcome(:,c)=="crash",1);
if isempty(k)
    % Worst condition might only time out: show its timeout and separately
    % show a crash from the worst-ranked condition that has crashes.
    k = find(Outcome(:,c)=="timeout",1);
end
fprintf('Worst condition: %s\n',char(Condition(worst)));
if ~isempty(k), plotEpisode(k,c,Paths,Actions,ActionTimes,MotorLimit,Condition,Outcome,D,L,'Task4_WorstEpisode.png'); end
if Crashes(worst)==0
    crashCondition = order(find(Crashes(order)>0,1));
    if ~isempty(crashCondition)
        k = find(Outcome(:,crashCondition)=="crash",1);
        plotEpisode(k,crashCondition,Paths,Actions,ActionTimes,MotorLimit,Condition,Outcome,D,L,'Task4_CrashExample.png');
    else
        fprintf('No crashes occurred; no crashed episode can be shown.\n');
    end
end
save('Task4_Results.mat','Starts','MassScale','MotorLimit','m0','Outcome','Times','Paths','Actions','ActionTimes','Summary');
% Cleanup restores the model even if an error occurs.
end

%% Local functions
function restoreModel(mws,m0,upper,lower,vis)
if bdIsLoaded('whrobot')
    set_param('whrobot','FastRestart','off');
    assignin(mws,'m',m0);
    set_param('whrobot/Saturation','UpperLimit',upper,'LowerLimit',lower);
    set_param('whrobot/visualization','Commented',vis);
end
end

function in = resetToState(in, x0, y0, theta0, v0, w0)
% Start the next simulation from a given state (model-workspace variables).
in = in.setVariable('x0', x0, 'Workspace', 'whrobot');
in = in.setVariable('y0', y0, 'Workspace', 'whrobot');
in = in.setVariable('theta0', max(min(theta0, pi), -pi + 1e-6), 'Workspace', 'whrobot');  % integrator limited to +/- pi
in = in.setVariable('v0', v0, 'Workspace', 'whrobot');
in = in.setVariable('w0', w0, 'Workspace', 'whrobot');
end

function outcome = classifyEpisode(ep)
% TA's original classification rule.
yEnd=ep.Observation.obs1.Data(2,1,end);
if yEnd < -1.5, outcome="success";
elseif ep.IsDone.Data(end), outcome="crash";
else, outcome="timeout";
end
end

function plotEpisode(k,c,Paths,Actions,ActionTimes,MotorLimit,Condition,Outcome,D,L,filename)
ob=Paths{k,c}; a=Actions{k,c}; t=ActionTimes{k,c}; lim=MotorLimit(c);
figure('Name','Mismatch example','Color','w'); tiledlayout(1,2);
nexttile; drawShelves(D,L); hold on;
plot(ob(1,:),ob(2,:),'b-','LineWidth',1.6);
plot(ob(1,1),ob(2,1),'go','MarkerFaceColor','g');
plot(ob(1,end),ob(2,end),'rs','MarkerFaceColor','r');
% Overlay nominal path for the identical initial state.
b=Paths{k,2}; plot(b(1,:),b(2,:),'k--','LineWidth',1.1);
title(sprintf('Start %d: %s',k,char(Outcome(k,c))));
nexttile; hold on;
% Reconstruct applied normalized commands by clipping logged requests.
applied=max(-lim,min(lim,a));
stairs(t,a(1,:),'b:'); stairs(t,a(2,:),'r:');
stairs(t,applied(1,:),'b-','LineWidth',1.3); stairs(t,applied(2,:),'r-','LineWidth',1.3);
yline(lim,'k--','HandleVisibility','off'); yline(-lim,'k--','HandleVisibility','off');
legend('Requested force','Requested torque','Clipped force','Clipped torque','Location','best');
xlabel('Time (s)'); ylabel('Normalized command'); grid on;
sgtitle(char(Condition(c))); exportgraphics(gcf,filename,'Resolution',200);
end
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
