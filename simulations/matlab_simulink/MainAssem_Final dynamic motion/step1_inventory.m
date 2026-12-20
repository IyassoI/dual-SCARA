%% STEP 1 - INVENTORY of the imported model (run this first)
% Writes MainAssem_inventory.txt in the current folder and prints it.
% Send me the printed text so I know the exact part / joint names.

mdl = 'MainAssem';
load_system(mdl);

fid = fopen([mdl '_inventory.txt'], 'w');
P = @(varargin) fprintf(fid, varargin{:});
clean = @(s) strrep(strrep(s, newline, ' '), '//', '/');

blks = find_system(mdl, 'SearchDepth', 1, 'Type', 'Block');

%% 1) All top-level blocks
P('=== TOP-LEVEL BLOCKS (name | library block) ===\n');
for i = 1:numel(blks)
    nm  = clean(get_param(blks{i}, 'Name'));
    ref = get_param(blks{i}, 'ReferenceBlock');
    P('%-40s | %s\n', nm, ref);
end

%% 2) Joints only
P('\n=== JOINTS ===\n');
for i = 1:numel(blks)
    ref = get_param(blks{i}, 'ReferenceBlock');
    if contains(ref, 'Joints/')
        P('%-30s | %s\n', clean(get_param(blks{i}, 'Name')), ref);
    end
end

%% 3) Rigid Transform blocks (these are where the importer locked things)
P('\n=== RIGID TRANSFORMS and what they connect ===\n');
for i = 1:numel(blks)
    ref = get_param(blks{i}, 'ReferenceBlock');
    if contains(ref, 'Rigid Transform')
        P('%-30s connects: %s\n', clean(get_param(blks{i}, 'Name')), ...
            strjoin(neighborNames(blks{i}, clean), ' <-> '));
    end
end

%% 4) Full connection list
P('\n=== CONNECTIONS (block -> neighbors) ===\n');
for i = 1:numel(blks)
    P('%s\n', clean(get_param(blks{i}, 'Name')));
    pc = get_param(blks{i}, 'PortConnectivity');
    for k = 1:numel(pc)
        nb = [pc(k).SrcBlock(:); pc(k).DstBlock(:)];
        nn = {};
        for m = 1:numel(nb)
            nn{end+1} = clean(get_param(nb(m), 'Name')); %#ok<AGROW>
        end
        P('    port %-8s -> %s\n', pc(k).Type, strjoin(nn, ', '));
    end
end

%% 5) Frame port names inside each part subsystem
P('\n=== FRAME PORTS INSIDE PART SUBSYSTEMS ===\n');
for i = 1:numel(blks)
    if strcmp(get_param(blks{i}, 'BlockType'), 'SubSystem') && ...
            isempty(get_param(blks{i}, 'ReferenceBlock'))
        ports = find_system(blks{i}, 'SearchDepth', 1, 'BlockType', 'PMIOPort');
        nm = cellfun(@(p) clean(get_param(p, 'Name')), ports, 'UniformOutput', false);
        P('%-30s : %s\n', clean(get_param(blks{i}, 'Name')), strjoin(nm', ', '));
    end
end

fclose(fid);
type([mdl '_inventory.txt']);

%% helper
function names = neighborNames(blk, clean)
    pc = get_param(blk, 'PortConnectivity');
    names = {};
    for k = 1:numel(pc)
        nb = [pc(k).SrcBlock(:); pc(k).DstBlock(:)];
        for m = 1:numel(nb)
            names{end+1} = clean(get_param(nb(m), 'Name')); %#ok<AGROW>
        end
    end
    names = unique(names);
end
