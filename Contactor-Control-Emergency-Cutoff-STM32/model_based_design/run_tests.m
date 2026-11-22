model = 'contactor_fsm';
load_system(model);

% Enable signal logging directly on the Chart's 4 output pins
chart_blocks = find_system(model, 'MaskType', 'Stateflow');
assert(~isempty(chart_blocks), 'No Stateflow Chart found in contactor_fsm.');
ph = get_param(chart_blocks{1}, 'PortHandles');
assert(length(ph.Outport) == 4, 'Expected 4 outputs on Chart (out_neg, out_pre, out_pos, state_id).');

for p = 1:4
    set_param(ph.Outport(p), 'DataLogging', 'on');
end

sb_block = [model '/Signal Builder'];
open_system(sb_block);
[~, ~, ~, group_names] = signalbuilder(sb_block);

fig = figure('Name', 'Project C - Step C2 Simulation Results', ...
             'Units', 'normalized', ...
             'OuterPosition', [0.05 0.08 0.90 0.85], ...
             'Color', 'w');

all_passed = true;

for idx = 1:length(group_names)
    signalbuilder(sb_block, 'activegroup', idx);
    
    simOut = sim(model, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
    logs = simOut.logsout;
    
    % Locate Port 4 (state_id) safely
    sig_state = logs{4}.Values;
    for k = 1:logs.numElements
        if logs{k}.PortIndex == 4
            sig_state = logs{k}.Values;
            break;
        end
    end
    
    t = sig_state.Time;
    state = double(squeeze(sig_state.Data));
    
    passed = false;
    switch idx
        case 1 % Normal Close: reaches CLOSED (2) then returns to OFF (0)
            passed = any(state == 2) && (state(end) == 0);
        case 2 % Precharge Timeout: ends in FAULT (3)
            passed = (state(end) == 3);
        case 3 % Welded Contactor: ends in FAULT (3)
            passed = (state(end) == 3);
        case 4 % Critical Fault: ends in EMERGENCY_OPEN (4)
            passed = (state(end) == 4);
    end
    
    if passed
        status_str = 'PASS';
    else
        status_str = 'FAIL';
        all_passed = false;
    end
    fprintf('[%s] Scenario %d (%s) -> final state_id = %d\n', ...
            status_str, idx, group_names{idx}, state(end));
    
    figure(fig);
    subplot(2, 2, idx);
    stairs(t, state, 'LineWidth', 1.8);
    ylim([-0.5 4.5]);
    yticks(0:4);
    yticklabels({'OFF', 'PRE', 'CLOSED', 'FAULT', 'EMERG'});
    grid on;
    title(sprintf('[%s] %s', status_str, strrep(group_names{idx}, '_', ' ')));
    xlabel('Time (s)');
    ylabel('State');
    drawnow;
end

saveas(fig, 'c2_simulation_results.png');