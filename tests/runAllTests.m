function [passCount, failCount, results] = runAllTests(throwOnFailure)
%RUNALLTESTS Run all unit and end-to-end tests in tests/ and print a PASS/FAIL table.
%   [passCount, failCount, results] = runAllTests()
%   [passCount, failCount, results] = runAllTests(throwOnFailure)
%
%   Discovers all test*.m files in tests/, executes them via matlab.unittest,
%   prints a per-test PASS/FAIL summary table, and throws an error (causing
%   non-zero exit in `matlab -batch`) if any test fails and throwOnFailure is true.

if nargin < 1 || isempty(throwOnFailure)
    throwOnFailure = true;
end

testsDir = fileparts(mfilename('fullpath'));
repoRoot = fileparts(testsDir);
addpath(repoRoot);
addpath(genpath(fullfile(repoRoot, 'src')));
addpath(testsDir);

testFiles = dir(fullfile(testsDir, 'test*.m'));
if isempty(testFiles)
    error('runAllTests:NoTestsFound', 'No test*.m files found in %s', testsDir);
end

% Deterministic order: module tests first, end-to-end last
preferredOrder = { ...
    'testFloorPlanAndSim.m', ...
    'testCalibrationAndPose.m', ...
    'testFeatureDetection.m', ...
    'testARRendering.m', ...
    'testCustomFloorPlans.m', ...
    'testEndToEndPipeline.m'};
orderedPaths = {};
for k = 1:numel(preferredOrder)
    p = fullfile(testsDir, preferredOrder{k});
    if isfile(p)
        orderedPaths{end+1} = p; %#ok<AGROW>
    end
end
for k = 1:numel(testFiles)
    p = fullfile(testsDir, testFiles(k).name);
    if ~ismember(p, orderedPaths)
        orderedPaths{end+1} = p; %#ok<AGROW>
    end
end

suite = [];
for k = 1:numel(orderedPaths)
    s = matlab.unittest.TestSuite.fromFile(orderedPaths{k});
    if isempty(suite)
        suite = s;
    else
        suite = [suite, s]; %#ok<AGROW>
    end
end

runner = matlab.unittest.TestRunner.withNoPlugins();
try
    runner.addPlugin(matlab.unittest.plugins.DiagnosticsRecordingPlugin);
catch
end
tStart = tic;
results = runner.run(suite);
totalTime = toc(tStart);

passCount = nnz([results.Passed]);
failCount = numel(results) - passCount;

fprintf('\n================================================================================\n');
fprintf('  AR-FloorPlan-3D-MATLAB Automated Test Suite Summary\n');
fprintf('================================================================================\n');
fprintf('%-58s | %-6s | %9s\n', 'Test Case', 'Status', 'Time (s)');
fprintf('%s-+-%s-+-%s\n', repmat('-', 1, 58), repmat('-', 1, 6), repmat('-', 1, 9));

for i = 1:numel(results)
    r = results(i);
    if r.Passed
        statusStr = 'PASS';
    else
        statusStr = 'FAIL';
    end
    nameStr = char(r.Name);
    if numel(nameStr) > 58
        nameStr = [nameStr(1:55), '...'];
    end
    fprintf('%-58s | %-6s | %9.3f\n', nameStr, statusStr, r.Duration);
end

fprintf('%s-+-%s-+-%s\n', repmat('-', 1, 58), repmat('-', 1, 6), repmat('-', 1, 9));
fprintf('TOTAL: %d tests | PASSED: %d | FAILED: %d | Elapsed: %.2f s\n', ...
    numel(results), passCount, failCount, totalTime);
fprintf('================================================================================\n\n');

if failCount > 0
    for i = 1:numel(results)
        if ~results(i).Passed
            fprintf(2, 'FAILED: %s\n', char(results(i).Name));
            try
                recs = results(i).Details.DiagnosticRecord;
                for rIdx = 1:numel(recs)
                    fprintf(2, '%s\n', recs(rIdx).Report);
                end
            catch
            end
        end
    end
    if throwOnFailure
        error('runAllTests:TestsFailed', '%d of %d tests failed.', failCount, numel(results));
    end
end
end
