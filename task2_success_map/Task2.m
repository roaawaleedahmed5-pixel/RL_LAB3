%% TASK 2 - Success map of pretrained agent (ID 2300124)
% Run this entire file. Keep it beside robotmodel.mat and whrobot.slx.
% To start over, set resumeGrid=false and resumeRandom=false.
clc; close all;
% Repository layout: shared inputs on path; outputs in this task's results folder.
taskDir = fileparts(mfilename('fullpath'));
repoDir = fileparts(taskDir);
addpath(fullfile(repoDir,'ta_files'),fullfile(repoDir,'shared'));
cd(fullfile(taskDir,'results'));

resumeGrid = true;
resumeRandom = true;
checkpoint = 'Task2_PartialResults.mat';
randomFile = 'Task2_RandomResults.mat';

% Recover the previous version's in-memory results if not yet saved.
if resumeGrid && ~isfile(checkpoint) && ...
        exist('Outcome','var') && exist('Paths','var') && ...
        exist('TimeToGoal','var') && exist('xValues','var') && ...
        exist('thetaValues','var')
    save(checkpoint,'Outcome','TimeToGoal','Paths','xValues','thetaValues');
end

%% Setup
rng(124);
load('robotmodel.mat','agent','env');
load_system('whrobot');
mws = get_param('whrobot','ModelWorkspace');
D = getVariable(mws,'D');
L = getVariable(mws,'L');
% Use the actual parameter order in the model collision block.
h = getVariable(mws,'h');
w = getVariable(mws,'w');
set_param('whrobot/visualization','Commented','on');
env.UseFastRestart = 'on';
opts = rlSimulationOptions('MaxSteps',120);
xValues = [-4.5:0.5:-2.5, 2.5:0.5:4.5];
thetaValues = -180:15:165;
y0 = 2.82;
nx = numel(xValues);
nt = numel(thetaValues);
% -1 pending, 0 invalid, 1 success, 2 crash, 3 timeout
Outcome = -ones(nt,nx);
TimeToGoal = nan(nt,nx);
Paths = cell(nt,nx);

%% Recover saved grid results
if resumeGrid && isfile(checkpoint)
    old = load(checkpoint);
    assert(isequal(old.xValues,xValues) && ...
        isequal(old.thetaValues,thetaValues) && ...
        isequal(size(old.Outcome),[nt nx]), ...
        'Checkpoint grid does not match this experiment.');
    % The old script used 0 for both pending and invalid starts.
    % Recheck all initial states; reuse only classified, nonempty paths.
    for i = 1:nx
        for j = 1:nt
            theta0 = max(min(deg2rad(thetaValues(j)),pi),-pi+1e-6);
            if checkCollision(xValues(i),y0,theta0,h,w,L,D)
                Outcome(j,i) = 0;
            elseif ismember(old.Outcome(j,i),1:3) && ~isempty(old.Paths{j,i})
                Outcome(j,i) = old.Outcome(j,i);
                Paths{j,i} = old.Paths{j,i};
                TimeToGoal(j,i) = old.TimeToGoal(j,i);
                % Old code used the final observation time; normalize
                % to the TA's elapsed-step convention for successful runs.
                if Outcome(j,i)==1
                    TimeToGoal(j,i) = (size(Paths{j,i},2)-1)*0.25;
                end
            end
        end
    end
    fprintf('Recovered %d simulated configurations.\n',nnz(Outcome>0));
end

%% Grid evaluation (checkpoint after every configuration)
tic;
for i = 1:nx
    for j = 1:nt
        if Outcome(j,i) ~= -1
            continue;
        end
        x0 = xValues(i);
        theta0 = max(min(deg2rad(thetaValues(j)),pi),-pi+1e-6);
        if checkCollision(x0,y0,theta0,h,w,L,D)
            Outcome(j,i) = 0;
            result = "invalid";
        else
            env.ResetFcn = @(in) resetToState(in,x0,y0,theta0,0,0);
            ep = sim(agent,env,opts);
            ob = reshape(ep.Observation.obs1.Data,6,[]);
            result = classifyEpisode(ep);
            switch result
                case "success"
                    Outcome(j,i) = 1;
                    TimeToGoal(j,i) = numel(ep.Reward.Data)*0.25;
                case "crash"
                    Outcome(j,i) = 2;
                case "timeout"
                    Outcome(j,i) = 3;
            end
            Paths{j,i} = ob;
        end
        % Save to a temporary file first, then replace the checkpoint.
        save('Task2_checkpoint_tmp.mat','Outcome','TimeToGoal','Paths', ...
            'xValues','thetaValues');
        movefile('Task2_checkpoint_tmp.mat',checkpoint,'f');
        fprintf('%3d/%d | x=%+.1f | heading=%+4d | %s\n', ...
            nnz(Outcome~=-1),nx*nt,x0,thetaValues(j),char(result));
    end
end
runtime = toc;
fprintf('Grid complete. Time in this run: %.1f s\n',runtime);
save('Task2_GridResults.mat','Outcome','TimeToGoal','Paths', ...
    'xValues','thetaValues','runtime');

%% Outcome and time-to-goal maps
figure('Name','Task 2 maps','Color','w');
tiledlayout(1,2);
ax1 = nexttile;
imagesc(1:nx,thetaValues,Outcome); axis xy;
colormap(ax1,[0.6 0.6 0.6;0.2 0.7 0.3;0.9 0.2 0.2;1 0.7 0.1]);
clim(ax1,[-0.5 3.5]);
cb = colorbar; cb.Ticks = 0:3;
cb.TickLabels = {'Invalid','Success','Crash','Timeout'};
xticks(1:nx); xticklabels(string(xValues));
xlabel('Initial x (m)'); ylabel('Initial heading (deg)');
title('Outcome map');
ax2 = nexttile;
im = imagesc(1:nx,thetaValues,TimeToGoal);
im.AlphaData = ~isnan(TimeToGoal);
axis xy; colormap(ax2,parula); colorbar;
xticks(1:nx); xticklabels(string(xValues));
xlabel('Initial x (m)'); ylabel('Initial heading (deg)');
title('Time to goal (s)');
exportgraphics(gcf,'Task2_Maps.png','Resolution',200);

%% Grid statistics
Successes = nnz(Outcome==1);
Crashes = nnz(Outcome==2);
Timeouts = nnz(Outcome==3);
Invalid = nnz(Outcome==0);
ValidRuns = Successes+Crashes+Timeouts;
SuccessRate = 100*Successes/ValidRuns;
MeanTime = mean(TimeToGoal(:),'omitnan');
MaxTime = max(TimeToGoal(:),[],'omitnan');
GridSummary = table(ValidRuns,Successes,Crashes,Timeouts,Invalid, ...
    SuccessRate,MeanTime,MaxTime);
disp(GridSummary);
writetable(GridSummary,'Task2_GridSummary.csv');
[j,i] = find(Outcome==2 | Outcome==3);
FailedStarts = table(reshape(xValues(i),[],1), ...
    reshape(thetaValues(j),[],1),Outcome(sub2ind(size(Outcome),j,i)), ...
    'VariableNames',{'x0','Heading_deg','Outcome'});
disp(FailedStarts);
writetable(FailedStarts,'Task2_FailedStarts.csv');
[j,i] = find(Outcome==0);
InvalidStarts = table(reshape(xValues(i),[],1), ...
    reshape(thetaValues(j),[],1),'VariableNames',{'x0','Heading_deg'});
disp(InvalidStarts);
writetable(InvalidStarts,'Task2_InvalidStarts.csv');

%% Plot slowest success and representative failures with policy fields
actor = getActor(agent);
exampleIndices = [];
exampleLabels = strings(0,1);
if Successes > 0
    [~,idx] = max(TimeToGoal(:),[],'omitnan');
    exampleIndices(end+1) = idx;
    exampleLabels(end+1) = "Slowest success";
end
for code = 2:3
    idx = find(Outcome==code,1);
    if ~isempty(idx)
        exampleIndices(end+1) = idx;
        if code==2, exampleLabels(end+1)="Example crash";
        else, exampleLabels(end+1)="Example timeout"; end
    end
end
for k = 1:numel(exampleIndices)
    [j,i] = ind2sub(size(Outcome),exampleIndices(k));
    ob = Paths{j,i};
    headingDeg = thetaValues(j);
    fprintf('%s: x=%+.1f, heading=%+d deg\n', ...
        char(exampleLabels(k)),xValues(i),headingDeg);
    figure('Name',char(exampleLabels(k)),'Color','w');
    tiledlayout(1,2);
    nexttile;
    drawShelves(D,L); hold on;
    plot(ob(1,:),ob(2,:),'b.-','LineWidth',1.5);
    for t = unique([1:6:size(ob,2),size(ob,2)])
        drawRobot(ob(1,t),ob(2,t),atan2(ob(3,t),ob(4,t)),h,w);
    end
    plot(ob(1,1),ob(2,1),'gs','MarkerFaceColor','g');
    plot(ob(1,end),ob(2,end),'rs','MarkerFaceColor','r');
    title(sprintf('%s: x=%.1f, heading=%d deg', ...
        char(exampleLabels(k)),xValues(i),headingDeg));
    nexttile;
    % Same policy-field method as TA live script, initial speed zero.
    [gx,gy] = meshgrid(-6:0.75:6,-2:0.75:7);
    n = numel(gx);
    obsGrid = [gx(:)';gy(:)';sind(headingDeg)*ones(1,n); ...
        cosd(headingDeg)*ones(1,n);zeros(2,n)];
    actGrid = getAction(actor,{reshape(obsGrid,6,1,[])});
    actGrid = squeeze(actGrid{1});
    drawShelves(D,L); hold on;
    quiver(gx(:),gy(:),actGrid(1,:)'.*cosd(headingDeg), ...
        actGrid(1,:)'.*sind(headingDeg),0.5,'b');
    scatter(gx(:),gy(:),35,actGrid(2,:)','filled');
    cb = colorbar; cb.Label.String = 'Turning torque'; clim([-1 1]);
    plot(xValues(i),y0,'kp','MarkerFaceColor','y','MarkerSize',12);
    title(sprintf('Policy field at heading %d deg',headingDeg));
    exportgraphics(gcf,sprintf('Task2_Example_%d.png',k),'Resolution',200);
end

%% Random-start comparison (TA settings: seed 7, 50 runs, 120 steps)
if resumeRandom && isfile(randomFile)
    savedRandom = load(randomFile,'RandomSummary');
    RandomSummary = savedRandom.RandomSummary;
else
    rng(7);
    env.ResetFcn = @resetRandomStart;
    randomOpts = rlSimulationOptions('MaxSteps',120,'NumSimulations',50);
    many = sim(agent,env,randomOpts);
    RandomSummary = summarizeRuns(many);
    save(randomFile,'RandomSummary','many');
end
disp(RandomSummary);
writetable(RandomSummary,'Task2_RandomSummary.csv');
fprintf('Grid success rate (valid starts): %.2f%%\n',SuccessRate);
fprintf('Random success rate: %.2f%%\n',RandomSummary.SuccessRate_pct);
env.UseFastRestart = 'off';
set_param('whrobot/visualization','Commented','off');
% No changes to the original model file are saved.

%% Local helper: same collision conditions as Simulink robot corners block
function collided = checkCollision(x,y,theta,h,w,L,D)
p = [h -h -h h; w w -w -w]/2;
R = [cos(theta) -sin(theta); sin(theta) cos(theta)];
p = R*p + [x;y];
cx = p(1,:); cy = p(2,:);
collided = any(inpolygon([-L;L],[D;D],cx,cy));
collided = collided || any((cy < D) & (abs(cx) > L));
collided = collided || any(inpolygon([-L;L],3*[D;D],cx,cy));
collided = collided || any((cy > 3*D) & (abs(cx) < L));
end

function in = resetToState(in, x0, y0, theta0, v0, w0)
% Start the next simulation from a given state (model-workspace variables).
in = in.setVariable('x0', x0, 'Workspace', 'whrobot');
in = in.setVariable('y0', y0, 'Workspace', 'whrobot');
in = in.setVariable('theta0', max(min(theta0, pi), -pi + 1e-6), 'Workspace', 'whrobot');  % integrator limited to +/- pi
in = in.setVariable('v0', v0, 'Workspace', 'whrobot');
in = in.setVariable('w0', w0, 'Workspace', 'whrobot');
end

function in = resetRandomStart(in)
% Random start state inside the free region beside the shelves.
side = sign(rand - 0.5);                                   % left or right of the gap
in = resetToState(in, side * (2.5 + 2 * rand), 2.7 + 0.6 * rand, pi * (2 * rand - 1), 0.5 * rand, 0.4 * rand - 0.2);
end

function outcome = classifyEpisode(ep)
% success: terminal y below the goal line; crash: terminated anywhere else; timeout: step limit reached.
yEnd = ep.Observation.obs1.Data(2, 1, end);
if yEnd < -1.5
    outcome = "success";
elseif ep.IsDone.Data(end)
    outcome = "crash";
else
    outcome = "timeout";
end
end

function tbl = summarizeRuns(runs)
% Success statistics over an array of simulation outputs.
n = numel(runs);
outcome = arrayfun(@classifyEpisode, runs);
steps = arrayfun(@(s) numel(s.Reward.Data), runs);
returns = arrayfun(@(s) sum(s.Reward.Data), runs);
ok = outcome == "success";
if any(ok), tGoal = steps(ok) * 0.25; else, tGoal = NaN; end
tbl = table(n, 100 * mean(ok), sum(outcome == "crash"), sum(outcome == "timeout"), ...
    mean(tGoal), min(tGoal), max(tGoal), mean(returns), ...
    'VariableNames', {'Runs', 'SuccessRate_pct', 'Crashes', 'Timeouts', ...
    'MeanTimeToGoal_s', 'MinTimeToGoal_s', 'MaxTimeToGoal_s', 'MeanReturn'});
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

function drawRobot(x, y, theta, h, w)
% Outline of the robot rectangle (length h along the heading, width w) at pose (x, y, theta).
c = [h -h -h h; w w -w -w] / 2;
R = [cos(theta) -sin(theta); sin(theta) cos(theta)];
p = R * c + [x; y];
patch(p(1, :), p(2, :), [0 0.75 0], 'FaceAlpha', 0.35, 'EdgeColor', [0 0.4 0], 'LineWidth', 1.2)
plot([x, x + 0.5 * h * cos(theta)], [y, y + 0.5 * h * sin(theta)], 'k-', 'LineWidth', 1.5, 'HandleVisibility', 'off')
end
