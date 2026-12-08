function report = prepare_rrt_parallel_pool(workerCount)
%PREPARE_RRT_PARALLEL_POOL Warm a process pool outside planning time.
%
% Call once when the harvesting application starts.  Online planning never
% starts or resizes a pool because pool startup must not consume the 30 s
% planning contract.

if nargin < 1 || isempty(workerCount)
    workerCount = 4;
end
validateattributes(workerCount,{'numeric'}, ...
    {"scalar","integer","positive"});

report = struct( ...
    "available",false, ...
    "created",false, ...
    "workerCount",0, ...
    "reason","");

if ~license("test","Distrib_Computing_Toolbox")
    report.reason = "parallel_computing_toolbox_unavailable";
    return;
end

pool = gcp("nocreate");
if isempty(pool)
    % Suppress MATLAB's "Starting parallel pool..." banner.  The pool is
    % still created once at application startup and then reused.
    evalc('pool = parpool("Processes",workerCount);');
    report.created = true;
elseif pool.NumWorkers < workerCount
    report.reason = "existing_pool_has_fewer_workers";
    report.workerCount = pool.NumWorkers;
    return;
end

report.available = true;
report.workerCount = pool.NumWorkers;
report.reason = "ready";
end
