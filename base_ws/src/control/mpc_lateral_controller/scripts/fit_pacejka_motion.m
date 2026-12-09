function fit_pacejka_motion(source, target, forceRegularization)
% Fit one effective Pacejka candidate on training-only CG rollout windows.
arguments
    source (1,1) string
    target (1,1) string
    forceRegularization (1,1) double {mustBeNonnegative} = 0.3
end
d = load(source);
transform = @(p) [exp(p(:, 1)), p(:, 2), exp(p(:, 3)), p(:, 4)];
rawPrior = [log(d.prior(:, 1)), d.prior(:, 2), log(d.prior(:, 3)), d.prior(:, 4)];
lower = repmat([log(0.1), .5, log(1000), -2], 2, 1);
upper = [log(500), 2, log(22000), 1; log(500), 2, log(18000), 1];
rawPrior = max(lower + 1e-7, min(upper - 1e-7, rawPrior));
slipGrid = [linspace(d.support(1, 1), d.support(1, 2), 25)', ...
            linspace(d.support(2, 1), d.support(2, 2), 25)'];
forcePrior = [magicFormula(d.prior(1, :), slipGrid(:, 1)), magicFormula(d.prior(2, :), slipGrid(:, 2))];
stiffnessPrior = prod(d.prior(:, 1:3), 2);
options = optimoptions("lsqnonlin", Display="off", FiniteDifferenceType="forward", ...
    MaxIterations=80, MaxFunctionEvaluations=920, TypicalX=ones(2, 4), StepTolerance=1e-6, ...
    FunctionTolerance=1e-6);
residual = @(raw) objective(raw, transform, d, rawPrior, slipGrid, forcePrior, stiffnessPrior, forceRegularization);

starts = {rawPrior};
stifferRear = rawPrior;
stifferRear(2, 1) = min(upper(2, 1) - 0.01, rawPrior(2, 1) + log(2));
starts{2} = stifferRear;
cost = inf;
for k = 1:numel(starts)
    [p, outputCost, ~, flag, details] = lsqnonlin(residual, starts{k}, lower, upper, options);
    if isfinite(outputCost) && outputCost < cost
        best = p;
        cost = outputCost;
        exitFlag = flag;
        bestDetails = details;
    end
end
assert(isfinite(cost), "No finite training refinement");
parameters = transform(best);
[~, training] = objective(best, transform, d, rawPrior, slipGrid, forcePrior, stiffnessPrior, forceRegularization);
report = struct("method", "Optimization Toolbox lsqnonlin, 0.5 and 1.0 s training-only motion and force prior", ...
    "source", source, "force_prior_weight", forceRegularization, "exit_flag", exitFlag, ...
    "iterations", bestDetails.iterations, "function_count", bestDetails.funcCount, "weighted_train_loss", cost, ...
    "prior_weighted_train_loss", sum(residual(rawPrior).^2), "training_diagnostics", training, ...
    "effective_inertia_kgm2", d.geometry(4), "parameters", parameters, ...
    "prior", d.prior, "zero_slip_stiffness_n_per_rad", prod(parameters(:,1:3), 2), ...
    "active_bound_near_1pct", min((best - lower) ./ (upper - lower), (upper - best) ./ (upper - lower)) < .01);
if ~isfolder(target)
    mkdir(target);
end
output = fopen(fullfile(target, "matlab_motion_refit.json"), "w");
guard = onCleanup(@() fclose(output));
fprintf(output, "%s\n", jsonencode(report, PrettyPrint=true));
yaml = fopen(fullfile(target, "pacejka_measured_support.yaml"), "w");
yamlGuard = onCleanup(@() fclose(yaml));
fprintf(yaml, "pacejka:\n  min_speed_mps: %.17g\n  max_speed_mps: %.17g\n", d.speed_range);
axles = ["front", "rear"];
keys = ["b_per_rad", "c", "d_n", "e", "min_slip_rad", "max_slip_rad"];
for i = 1:numel(axles)
    fprintf(yaml, "  %s:\n", axles(i));
    coefficients = [parameters(i, :), d.support(i, :)];
    for j = 1:numel(keys)
        fprintf(yaml, "    %s: %.17g\n", keys(j), coefficients(j));
    end
end
end

function [errors, details] = objective(raw, physical, data, rawPrior, grid, forcePrior, stiffnessPrior, priorWeight)
parameters = physical(raw);
short = predict(data.half, data, parameters);
long = predict(data.full, data, parameters);
force = [magicFormula(parameters(1,:), grid(:,1)), magicFormula(parameters(2,:), grid(:,2))];
priorError = (force - forcePrior) ./ [2200, 1200];
stiffness = log(prod(parameters(:, 1:3), 2) ./ stiffnessPrior);
latent = (raw - rawPrior) ./ [1.2, .45, 1.1, 1.3];
errors = [short.residual; long.residual; sqrt(priorWeight/25) * priorError(:); ...
          sqrt(priorWeight) * .5 * stiffness; sqrt(.05) * latent(:)];
if nargout > 1
    details = struct("half", rmfield(short, "residual"), "full", rmfield(long, "residual"), ...
        "prior_force_rmse_n", sqrt(mean((force - forcePrior).^2)), ...
        "stiffness_relative_to_force_prior", exp(stiffness));
end
end

function result = predict(group, data, p)
n = size(group.vx, 2);
y = [group.vy(:, 1), group.r(:, 1)];
worst = zeros(size(y));
observer = round(linspace(1, n, 4));
observedResiduals = {};
for k = 1:n-1
    speed = (group.vx(:, k) + group.vx(:, k+1)) / 2;
    steer = (group.steer(:, k) + group.steer(:, k+1)) / 2;
    [k1, e1] = derivative(y, speed, steer, data, p);
    [k2, e2] = derivative(y + data.dt / 2 * k1, speed, steer, data, p);
    [k3, e3] = derivative(y + data.dt / 2 * k2, speed, steer, data, p);
    [k4, e4] = derivative(y + data.dt * k3, speed, steer, data, p);
    y = y + data.dt / 6 * (k1 + 2*k2 + 2*k3 + k4);
    worst = max(worst, max(max(e1, e2), max(e3, e4)));
    if any(observer(2:end) == k+1)
        observedResiduals{end+1} = y - [group.vy(:, k+1), group.r(:, k+1)]; %#ok<AGROW>
    end
end
normalized = vertcat(observedResiduals{:}) ./ [.06, .025];
weight = repmat(sqrt(group.weight / (2*numel(observedResiduals))), numel(observedResiduals), 1);
robust = sqrt(2 ./ (sqrt(1 + (normalized / 3).^2) + 1)) .* normalized .* weight;
overshoot = worst / deg2rad(.25) .* sqrt(2.0 * group.weight);
result = struct("residual", [robust(:); overshoot(:)], "training_windows", size(group.vx, 1), ...
    "inside_support_windows", sum(all(worst <= 0, 2)), "terminal_rmse_vy_yaw", sqrt(mean(observedResiduals{end}.^2)), ...
    "max_outside_support_deg", rad2deg(max(worst)));
end

function [f, outside] = derivative(y, speed, steer, data, p)
lf = data.geometry(2);
lr = data.geometry(3);
a = [steer - atan2(y(:, 1) + lf * y(:, 2), speed), -atan2(y(:, 1) - lr * y(:, 2), speed)];
clipped = max(data.support(:,1)', min(data.support(:,2)', a));
outside = abs(a - clipped);
front = magicFormula(p(1,:), clipped(:,1)) .* cos(steer);
rear = magicFormula(p(2,:), clipped(:,2));
f = [(front + rear) / data.geometry(1) - speed .* y(:, 2), (lf * front - lr * rear) / data.geometry(4)];
end

function fy = magicFormula(p, a)
x = p(1) * a;
fy = p(3) * sin(p(2) * atan(x - p(4) * (x - atan(x))));
end
