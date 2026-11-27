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