function fit_pacejka_matlab(samplesCsv, outputDir, speedRangeMps)
% Fit separate pure-lateral axle curves with the Optimization Toolbox.
arguments
    samplesCsv (1,1) string
    outputDir (1,1) string
    speedRangeMps (1,2) double = [NaN NaN]
end

exportOverlay = ~all(isnan(speedRangeMps));
if exportOverlay
    assert(all(isfinite(speedRangeMps)) && speedRangeMps(1) > 0 && ...
        speedRangeMps(2) > speedRangeMps(1), "Provide an ordered positive speed interval in m/s");
end
samples = readtable(samplesCsv, TextType="string");
required = ["axle", "split", "run_id", "alpha_rad", "force_n"];
assert(all(ismember(required, string(samples.Properties.VariableNames))), ...
    "Input CSV must contain %s", strjoin(required, ", "));
assert(all(isfinite(samples.alpha_rad)) && all(isfinite(samples.force_n)), ...
    "Slip and force observations must be finite");
if ~isfolder(outputDir)
    mkdir(outputDir);
end

combined = struct("source", char(samplesCsv), "release", version("-release"), ...
    "solver", "Optimization Toolbox lsqnonlin", "fit_type", "pure lateral effective axle");
fig = figure(Visible="off", Position=[100 100 1200 520]);
tiles = tiledlayout(fig, 1, 2, TileSpacing="compact");
for axle = ["front", "rear"]
    train = samples(samples.axle == axle & ismember(samples.split, ["train", "fit"]), :);
    holdout = samples(samples.axle == axle & samples.split == "holdout", :);
    assert(~isempty(train) && ~isempty(holdout), "Missing training or holdout data for %s", axle);
    assert(isempty(intersect(train.run_id, holdout.run_id)), "Training and holdout share a run");
    [limits, selected, bins] = measuredSupport(train);
    train = train(selected, :);
    if ismember("weight", string(train.Properties.VariableNames))
        assert(all(isfinite(train.weight) & train.weight > 0), "Fit weights must be positive and finite");
        weights = train.weight;
    else
        [~, ~, bucket] = unique(table(train.run_id, bins(selected)));
        count = accumarray(bucket, 1);
        weights = 1 ./ count(bucket);
    end
    weights = weights / mean(weights);
    [coefficients, fitInfo] = fitAxle(train.alpha_rad, train.force_n, weights);
    available = height(holdout);
    holdout = holdout(holdout.alpha_rad >= limits(1) & holdout.alpha_rad <= limits(2), :);
    assert(~isempty(holdout), "No holdout observations inside measured support for %s", axle);

    smallSlip = abs(train.alpha_rad) <= deg2rad(1);
    x = train.alpha_rad(smallSlip);
    y = train.force_n(smallSlip);
    w = weights(smallSlip);
    stiffness = sum(w .* x .* y) / sum(w .* x.^2);
    response = magicFormula(coefficients, holdout.alpha_rad);
    combined.(axle) = struct("b_per_rad", coefficients(1), "c", coefficients(2), ...
        "d_n", coefficients(3), "e", coefficients(4), "min_slip_rad", limits(1), ...
        "max_slip_rad", limits(2), "zero_slip_stiffness_n_per_rad", prod(coefficients(1:3)), ...
        "training_samples", height(train), "training_runs", numel(unique(train.run_id)), ...
        "holdout_available", available, "holdout_supported", height(holdout), ...
        "holdout_pacejka_rmse_n", sqrt(mean((response - holdout.force_n).^2)), ...
        "holdout_linear_rmse_n", sqrt(mean((stiffness * holdout.alpha_rad - holdout.force_n).^2)), ...
        "linear_stiffness_n_per_rad", stiffness, "fit_diagnostics", fitInfo);

    angle = linspace(limits(1), limits(2), 250)';
    axes = nexttile(tiles);
    hold(axes, "on");
    scatter(axes, rad2deg(holdout.alpha_rad), holdout.force_n, 6, "filled", ...
        MarkerFaceAlpha=.2, DisplayName="Held-out measurements");
    plot(axes, rad2deg(angle), magicFormula(coefficients, angle), LineWidth=2, DisplayName="Pacejka");
    plot(axes, rad2deg(angle), stiffness * angle, "--", LineWidth=1.5, DisplayName="Linear force fit");
    grid(axes, "on");
    title(axes, axle + " axle");
    xlabel(axes, "Signed slip angle (deg)");
    ylabel(axes, "Lateral force (N)");
    legend(axes, Location="best");
end
exportgraphics(fig, fullfile(outputDir, "matlab_heldout_axle_force.png"), Resolution=170);
close(fig);
file = fopen(fullfile(outputDir, "matlab_pacejka_fit.json"), "w");
assert(file >= 0, "Could not write the MATLAB result");
cleanup = onCleanup(@() fclose(file));
fprintf(file, "%s\n", jsonencode(combined, PrettyPrint=true));
if exportOverlay
    writeOverlay(outputDir, combined, speedRangeMps);
end
end

function writeOverlay(outputDir, report, speedRangeMps)
file = fopen(fullfile(outputDir, "pacejka_measured_support.yaml"), "w");
assert(file >= 0, "Could not write the Pacejka configuration");
cleanup = onCleanup(@() fclose(file));
fprintf(file, "pacejka:\n  min_speed_mps: %.17g\n  max_speed_mps: %.17g\n", speedRangeMps);
for axle = ["front", "rear"]
    fprintf(file, "  %s:\n", axle);
    for field = ["b_per_rad", "c", "d_n", "e", "min_slip_rad", "max_slip_rad"]
        fprintf(file, "    %s: %.17g\n", field, report.(axle).(field));
    end
end
end

function [limits, selected, bin] = measuredSupport(samples)
binWidth = deg2rad(.25);
bin = floor(samples.alpha_rad / binWidth + .5);
passed = [];
for k = unique(bin)'
    subset = bin == k;
    if nnz(subset) >= 15 && numel(unique(samples.run_id(subset))) >= 2
        passed(end+1) = k; %#ok<AGROW>
    end
end
assert(ismember(0, passed), "No supported zero-slip bin");
left = 0;
right = 0;
while ismember(left - 1, passed)
    left = left - 1;
end
while ismember(right + 1, passed)
    right = right + 1;
end
assert(left < 0 && right > 0, "Measured support must cover both directions");
limits = [left, right] * binWidth;
selected = samples.alpha_rad >= limits(1) & samples.alpha_rad <= limits(2);
end

function [best, report] = fitAxle(alpha, force, weights)
scale = max(abs(force));
assert(scale > 0, "No observed lateral response");
lower = [.05 .5 .2 * scale -2];
upper = [500 2 5 * scale 1];
options = optimoptions("lsqnonlin", Display="off", MaxIterations=250, ...
    MaxFunctionEvaluations=2000, TypicalX=[25 1.4 scale 1]);
residual = @(p) sqrt(weights) .* ((magicFormula(p, alpha) - force) / scale);
bestCost = inf;
for b = [10 35 120]
    for c = [1.0 1.4 1.8]
        [p, cost, ~, exitFlag, ~, ~, jacobian] = lsqnonlin( ...
            residual, [b c 1.2 * scale 0], lower, upper, options);
        if exitFlag > 0 && cost < bestCost
            best = p;
            bestCost = cost;
            bestJacobian = jacobian;
            bestExit = exitFlag;
        end
    end
end
assert(isfinite(bestCost), "No Pacejka fit converged");
scaledJacobian = bestJacobian ./ max(vecnorm(bestJacobian), eps);
singularValues = svd(full(scaledJacobian), 0);
range = upper - lower;
atBound = min((best - lower) ./ range, (upper - best) ./ range) < .01;
report = struct("normalized_residual_sum_squares", bestCost, "exit_flag", bestExit, ...
    "normalized_jacobian_singular_values", singularValues', "near_parameter_bound", atBound);
end

function force = magicFormula(p, angle)
bAlpha = p(1) * angle;
force = p(3) * sin(p(2) * atan(bAlpha - p(4) * (bAlpha - atan(bAlpha))));
end
