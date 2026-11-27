function pindi_plot
% Import ULogs from data/ulg, then run the original PINDI plotting scripts.
project = fileparts(mfilename('fullpath'));
source = fullfile(project, 'data', 'ulg');
if ~isfolder(source) || isempty(dir(fullfile(source, '*.ulg')))
    error('Copy the SIH ULogs into %s before plotting.', source);
end
output = tempname;
mkdir(output);
cleanup = onCleanup(@() rmdir(output, 's')); %#ok<NASGU>

python = project_python(project);
run_checked(sprintf('%s -B -X utf8 %s %s %s', quoted(python), ...
    quoted(fullfile(project, 'compat', 'import_ulog.py')), quoted(source), quoted(output)));

materialize_legacy_inputs(output, 'exp1-corrected', project);
materialize_legacy_inputs(output, 'tracking', project);
materialize_legacy_inputs(output, 'rms', project);

results = fullfile(project, 'results');
if ~isfolder(results), mkdir(results); end
scripts = {'test5_2_1_1_replay.m', 'test5_2_1_2.m', 'test5_2_1_3.m', ...
           'test5_2_2.m', 'test5_2_2RMS.m'};
for index = 1:numel(scripts)
    run_original(fullfile(project, scripts{index}));
end
fprintf('Figures saved to %s\n', results);
end

function run_original(file)
% The original scripts clear their workspace before plotting.
run(file);
end

function python = project_python(project)
environment = fullfile(project, '.venv');
if ispc
    launcher = 'py -3.12';
    python = fullfile(environment, 'Scripts', 'python.exe');
else
    launcher = 'python3';
    python = fullfile(environment, 'bin', 'python3');
end
ready = fullfile(environment, 'pindi-dependencies-installed');
if ~isfile(python)
    [status, details] = system(sprintf('%s -m venv %s', launcher, quoted(environment)));
    if status ~= 0
        error('Creating the Python environment failed. On Windows, install Python 3.12 with the Python launcher.\n%s', details);
    end
end
if ~isfile(ready)
    run_checked(sprintf('%s -m pip install -r %s', quoted(python), ...
        quoted(fullfile(project, 'compat', 'requirements.txt'))));
    fclose(fopen(ready, 'w'));
end
end

function run_checked(command)
[status, details] = system(command);
if status ~= 0
    error('%s', details);
end
end

function text = quoted(value)
text = ['"', value, '"'];
end
