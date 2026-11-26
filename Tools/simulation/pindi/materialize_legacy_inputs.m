function materialize_legacy_inputs(bundle, part)
% Convert topic CSVs to the log.data MAT files consumed by PINDI.
switch part
    case 'rms'
        dirs = dir(fullfile(bundle, 'tables', 'test2_alloc_data', '*_*'));
        named = {};
    case 'exp1'
        dirs = [dir(fullfile(bundle, 'tables', 'test1_2_time_const_data', '*_*')); ...
                dir(fullfile(bundle, 'tables', 'test1_2_k_data', '*_*'))];
        named = {'01_43_51','07_12_00'};
    case 'tracking'
        dirs = [];
        named = {'12_02_42'};
    otherwise
        error('Unknown input group: %s', part);
end
sources = cellfun(@(name) fullfile(bundle,'tables',name), named, 'UniformOutput', false);
for i = 1:numel(dirs)
    sources{end+1} = fullfile(dirs(i).folder, dirs(i).name);
end
assert(~isempty(sources));
for i = 1:numel(sources)
    src = sources{i};
    rel = erase(src, [fullfile(bundle, 'tables'), filesep]);
    file = fullfile(bundle, 'legacy_project', 'data', [rel, '.mat']);
    parent = fileparts(file);
    if ~isfolder(parent), mkdir(parent); end
    log = struct('data', struct());
    topics = dir(fullfile(src, '*.csv'));
    assert(~isempty(topics), 'No topics in %s', src);
    for k = 1:numel(topics)
        [~, name] = fileparts(topics(k).name);
        topic = readtable(fullfile(src, topics(k).name), 'VariableNamingRule', 'preserve');
        topic.Properties.VariableDescriptions = topic.Properties.VariableNames;
        topic.Properties.VariableNames = matlab.lang.makeValidName(topic.Properties.VariableNames);
        log.data.(name) = topic;
    end
    save(file, 'log', '-v7.3');
    fprintf('Prepared %s\n', rel);
end
end
