%% STEP 2 - FIX the model automatically (works on a COPY: MainAssem_fixed)
% 1) deletes the rigid links the importer added for gear / rack-pinion mates
% 2) switches every Revolute/Prismatic joint to "Provided by Input"
%    and drives each one with a Constant(0) through a Simulink-PS Converter
% 3) sets stop time, updates the diagram and runs the simulation
%
% EDIT THE CONFIG BLOCK BELOW if names differ in your step1 inventory.

%% ---------------- CONFIG ----------------
src = 'MainAssem';
mdl = 'MainAssem_fixed';

% Part pairs whose importer-added rigid link must be removed
% (GearMate1, GearMate2, RackPinionMate1 from MainAssem_error.txt)
breakLinks = { ...
    'Part4_1_RIGID',  'Part3_1_RIGID'; ...
    'base_1_RIGID',   'Part4_2_1_RIGID'; ...
    'claw_1_RIGID',   'claw_gear_solid_1_RIGID' };

% Joints to actuate: 'all' or a cell array like {'Revolute1','Prismatic1'}
actuateJoints = 'all';

stopTime = '10';
%% ----------------------------------------

load_system(src);
save_system(src, mdl);          % work on a copy, original stays untouched

%% 1) Remove the rigid links
for i = 1:size(breakLinks, 1)
    A  = [mdl '/' breakLinks{i, 1}];
    B  = [mdl '/' breakLinks{i, 2}];
    hA = get_param(A, 'Handle');
    hB = get_param(B, 'Handle');
    done = false;

    % case a) a Rigid Transform block sits between A and B
    for n = nbrs(hA)'
        ref = get_param(n, 'ReferenceBlock');
        if contains(ref, 'Rigid Transform') && ismember(n, nbrs(hB))
            fprintf('Deleting %s (between %s and %s)\n', ...
                get_param(n, 'Name'), breakLinks{i, 1}, breakLinks{i, 2});
            delete_block(n);
            done = true;
            break
        end
    end

    % case b) A and B are wired directly
    if ~done && ismember(hB, nbrs(hA))
        ph = get_param(hA, 'PortHandles');
        for p = [ph.LConn ph.RConn]
            ln = get_param(p, 'Line');
            if ln > 0
                s = get_param(ln, 'SrcBlockHandle');
                d = get_param(ln, 'DstBlockHandle');
                if any([s d] == hB)
                    delete_line(ln);
                    fprintf('Deleted direct line %s <-> %s\n', ...
                        breakLinks{i, 1}, breakLinks{i, 2});
                    done = true;
                    break
                end
            end
        end
    end

    if ~done
        warning('No rigid link found between %s and %s - check step1 inventory.', ...
            breakLinks{i, 1}, breakLinks{i, 2});
    end
end

%% 2) Actuate joints
js = [find_system(mdl, 'SearchDepth', 1, 'ReferenceBlock', 'sm_lib/Joints/Revolute Joint'); ...
      find_system(mdl, 'SearchDepth', 1, 'ReferenceBlock', 'sm_lib/Joints/Prismatic Joint')];

if ~ischar(actuateJoints) || ~strcmp(actuateJoints, 'all')
    keep = false(size(js));
    for k = 1:numel(js)
        keep(k) = any(strcmp(get_param(js{k}, 'Name'), actuateJoints));
    end
    js = js(keep);
end

for k = 1:numel(js)
    j  = js{k};
    nm = get_param(j, 'Name');
    try
        set_param(j, 'MotionActuationMode', 'InputMotion');
    catch
        warning('Could not set motion input on %s', nm);
        continue
    end

    ph    = get_param(j, 'PortHandles');
    allp  = [ph.LConn ph.RConn];
    free  = [];
    for p = allp
        if get_param(p, 'Line') <= 0, free(end+1) = p; end %#ok<SAGROW>
    end
    free = setdiff(free, [ph.LConn(1) ph.RConn(1)]);   % ignore base / follower
    if numel(free) ~= 1
        warning('%s: expected 1 free input port, found %d - connect it manually.', nm, numel(free));
        continue
    end

    pos  = get_param(j, 'Position');
    cName = [mdl '/' nm '_cmd'];
    sName = [mdl '/' nm '_conv'];
    add_block('simulink/Sources/Constant', cName, 'Value', '0', ...
        'Position', [pos(1)-250 pos(4)+60 pos(1)-200 pos(4)+80]);
    add_block('nesl_utility/Simulink-PS Converter', sName, ...
        'Position', [pos(1)-150 pos(4)+55 pos(1)-100 pos(4)+85]);
    pc = get_param(cName, 'PortHandles');
    ps = get_param(sName, 'PortHandles');
    add_line(mdl, pc.Outport(1), ps.Inport(1), 'autorouting', 'on');
    add_line(mdl, ps.RConn(1), free(1), 'autorouting', 'on');
    fprintf('Actuated %s (command block: %s_cmd)\n', nm, nm);
end

%% 3) Checks, update, simulate
if isempty(find_system(mdl, 'SearchDepth', 1, 'ReferenceBlock', 'nesl_utility/Solver Configuration'))
    warning('No Solver Configuration block found - add one and connect it to the model.');
end
set_param(mdl, 'StopTime', stopTime);

try
    set_param(mdl, 'SimulationCommand', 'update');
    sim(mdl);
    disp('Simulation finished OK.');
catch ME
    disp('--- SIMULATION ERROR (send me this) ---');
    disp(ME.message);
    for k = 1:numel(ME.cause)
        disp(ME.cause{k}.message);
    end
end
save_system(mdl);

%% helper: handles of all blocks connected to a block
function nb = nbrs(blk)
    pc = get_param(blk, 'PortConnectivity');
    nb = [];
    for k = 1:numel(pc)
        nb = [nb; pc(k).SrcBlock(:); pc(k).DstBlock(:)]; %#ok<AGROW>
    end
    nb = unique(nb);
end
