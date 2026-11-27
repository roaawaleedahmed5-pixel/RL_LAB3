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